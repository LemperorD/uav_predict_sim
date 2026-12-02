"""Supervised causal endpoint differentiation with polynomial residual skips."""
from dataclasses import asdict, dataclass
import math

import numpy as np
import torch
from torch import nn

from uav_dynamics.geometry import exp, log, matrix, quaternion
from uav_limm.backbones import SinusoidalPosition

# Fixed physical scales, never fitted to test/validation labels.
SCALES = np.array(
    [1.0] * 3 + [0.15] * 3 + [3.0] * 3 + [4.0] * 3 + [1.0] * 3 + [2.0] * 3,
    dtype=np.float32,
)


@dataclass
class Config:
    history: int = 51
    dt: float = 0.02
    hidden: int = 48
    layers: int = 2
    heads: int = 4
    kind: str = "lstm"
    degree: int = 3
    gravity: float = 9.8
    tolerance: float = 0.2

    def __post_init__(self):
        if (
            self.history < 5
            or self.hidden < 4
            or self.layers < 1
            or not 2 <= self.degree < self.history
        ):
            raise ValueError("Invalid window/model dimensions")
        if (
            self.kind not in ("lstm", "transformer")
            or self.heads < 1
            or self.hidden % self.heads
        ):
            raise ValueError("Invalid backbone/attention heads")
        if (
            not np.isfinite([self.dt, self.gravity, self.tolerance]).all()
            or self.dt <= 0
            or self.gravity <= 0
            or not 0 <= self.tolerance <= 0.5
        ):
            raise ValueError("Invalid physical/time parameters")


def encode_window(poses, config):
    """Only observed poses [H,7] -> features[H,6], polynomial endpoint[18].

    Output blocks: p residual, local attitude residual, v, a, omega, alpha.
    All rotation derivatives are expressed in the current body frame.
    """
    poses = np.asarray(poses, dtype=np.float64)
    if (
        poses.shape != (config.history, 7)
        or not np.isfinite(poses).all()
        or np.any(np.linalg.norm(poses[:, 3:], axis=1) < 1e-8)
    ):
        raise ValueError("Expected finite [history,7] poses with nonzero quaternions")
    r = np.array([matrix(q) for q in poses[:, 3:]])
    reference = r[-1]
    local = np.array([log(reference.T @ ri) for ri in r])
    relative = poses[:, :3] - poses[-1, :3]
    features = np.column_stack((relative / 5.0, local))
    t = np.arange(1 - config.history, 1) * config.dt
    design = np.column_stack(
        [t ** i / math.factorial(i) for i in range(config.degree + 1)]
    )
    coefficients = np.linalg.pinv(design) @ np.column_stack((relative, local))
    # Correct exponential-coordinate derivatives when fitted theta(0) != 0:
    # finite perturbation of fitted R(t), used for baseline omega/alpha.
    h = 1e-3

    def fitted(s):
        theta = sum(
            coefficients[i, 3:] * s ** i / math.factorial(i)
            for i in range(config.degree + 1)
        )
        return exp(theta)

    r0, rp, rm = fitted(0), fitted(h), fitted(-h)
    rd = (rp - rm) / (2 * h)
    rdd = (rp - 2 * r0 + rm) / (h * h)

    def vee_skew(m):
        return np.array([m[2, 1] - m[1, 2], m[0, 2] - m[2, 0], m[1, 0] - m[0, 1]]) * 0.5

    w = vee_skew(r0.T @ rd)
    alpha = vee_skew(rd.T @ rd + r0.T @ rdd)
    baseline = np.r_[
        coefficients[0, :3],
        coefficients[0, 3:],
        coefficients[1, :3],
        coefficients[2, :3],
        w,
        alpha,
    ]
    return features.astype(np.float32), baseline.astype(np.float32)


class NeuralDifferentiator(nn.Module):
    def __init__(self, config=None):
        super().__init__()
        self.config = config or Config()
        c = self.config
        self.register_buffer("scales", torch.tensor(SCALES))
        if c.kind == "lstm":
            self.encoder = nn.LSTM(6, c.hidden, num_layers=c.layers, batch_first=True)
        else:
            self.embedding = nn.Linear(6, c.hidden)
            self.position = SinusoidalPosition()
            layer = nn.TransformerEncoderLayer(
                c.hidden,
                c.heads,
                2 * c.hidden,
                dropout=0.0,
                batch_first=True,
                activation="gelu",
            )
            self.encoder = nn.TransformerEncoder(
                layer, c.layers, enable_nested_tensor=False
            )
            # Initialize independently: TransformerEncoder clones layer parameters.
            for block in self.encoder.layers:
                for name, p in block.named_parameters():
                    if p.ndim > 1:
                        nn.init.xavier_uniform_(p)
        self.head = nn.Sequential(
            nn.Linear(c.hidden + 18, c.hidden), nn.GELU(), nn.Linear(c.hidden, 18)
        )
        nn.init.zeros_(self.head[-1].weight)
        nn.init.zeros_(self.head[-1].bias)

    def forward(self, features, baseline):
        if (
            features.ndim != 3
            or features.shape[1:] != (self.config.history, 6)
            or baseline.shape != (features.shape[0], 18)
        ):
            raise ValueError("Expected features[B,H,6] and baseline[B,18]")
        if self.config.kind == "lstm":
            _, (h, _) = self.encoder(features)
            encoded = h[-1]
        else:
            value = self.position(self.embedding(features))
            # All tokens belong to the already observed window; no future tokens.
            encoded = self.encoder(value)[:, -1]
        return (
            baseline
            + self.head(torch.cat((encoded, baseline / self.scales), dim=-1))
            * self.scales
        )

    def loss(self, features, baseline, target):
        return ((self(features, baseline) - target) / self.scales).square().mean()


def decode_estimate(poses, values, gravity=9.8):
    """Decode endpoint correction and derivatives; c is a force-axis projection."""
    p = poses[-1, :3] + values[:3]
    r = matrix(poses[-1, 3:]) @ exp(values[3:6])
    v, a, w, alpha = values[6:9], values[9:12], values[12:15], values[15:18]
    c = float(np.dot(a + [0, 0, gravity], r[:, 2]))
    perpendicular = a + [0, 0, gravity] - c * r[:, 2]
    return {
        "position": p,
        "quaternion": quaternion(r),
        "velocity": v,
        "acceleration": a,
        "omega": w,
        "angular_acceleration": alpha,
        "specific_thrust": c,
        "perpendicular_force_residual": perpendicular,
    }


def save_model(path, model, metadata):
    torch.save(
        {
            "format": 1,
            "config": asdict(model.config),
            "state_dict": model.state_dict(),
            "metadata": metadata,
        },
        path,
    )


def load_model(path):
    payload = torch.load(path, map_location="cpu", weights_only=True)
    if payload.get("format") != 1:
        raise ValueError("Unsupported differentiator checkpoint")
    model = NeuralDifferentiator(Config(**payload["config"]))
    model.load_state_dict(payload["state_dict"])
    return model.eval(), payload

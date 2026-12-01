"""Independent analytic flight splits for supervised pose derivative estimation."""
import hashlib
import json
from pathlib import Path

import numpy as np
import torch
from torch.utils.data import Dataset

from uav_dynamics.geometry import exp, log, matrix, quaternion
from .model import encode_window


def analytic(t, params):
    t = np.atleast_1d(t)
    amp = np.asarray(params["amp"])
    freq = np.asarray(params["frequency"])
    phase = np.asarray(params["phase"])
    angle = t[:, None, None] * freq + phase
    p = (
        np.sum(amp * np.sin(angle), axis=-1)
        + t[:, None] * params["drift"]
        + params["origin"]
    )
    v = np.sum(amp * freq * np.cos(angle), axis=-1) + params["drift"]
    a = -np.sum(amp * freq ** 2 * np.sin(angle), axis=-1)
    yaw = (
        params["yaw_amp"] * np.sin(params["yaw_freq"] * t + params["yaw_phase"])
        + params["yaw_rate"] * t
    )
    force = a + [0, 0, 9.8]
    b3 = force / np.linalg.norm(force, axis=1, keepdims=True)
    yc = np.column_stack((-np.sin(yaw), np.cos(yaw), np.zeros(len(t))))
    b1 = np.cross(yc, b3)
    b1 /= np.linalg.norm(b1, axis=1, keepdims=True)
    b2 = np.cross(b3, b1)
    return p, v, a, np.stack((b1, b2, b3), axis=-1)


def rotation_derivatives(t, params, h=0.001):
    r = analytic(t, params)[3]
    rp = analytic(t + h, params)[3]
    rm = analytic(t - h, params)[3]
    rd = (rp - rm) / (2 * h)
    rdd = (rp - 2 * r + rm) / (h * h)
    wmat = np.swapaxes(r, -1, -2) @ rd
    amat = np.swapaxes(rd, -1, -2) @ rd + np.swapaxes(r, -1, -2) @ rdd

    def vee(m):
        return 0.5 * np.stack(
            (m[:, 2, 1] - m[:, 1, 2], m[:, 0, 2] - m[:, 2, 0], m[:, 1, 0] - m[:, 0, 1]),
            axis=-1,
        )

    return vee(wmat), vee(amat)


def generate_flight(
    seed, frequency_range=(0.2, 1.2), duration=20.0, dt=0.02, kind="mixed"
):
    rng = np.random.default_rng(seed)
    params = {
        "amp": rng.uniform(0.3, 2.5, (3, 2)).tolist(),
        "frequency": rng.uniform(*frequency_range, (3, 2)).tolist(),
        "phase": rng.uniform(-np.pi, np.pi, (3, 2)).tolist(),
        "drift": rng.uniform(-0.4, 0.4, 3).tolist(),
        "origin": rng.uniform(-5, 5, 3).tolist(),
        "yaw_amp": float(rng.uniform(0.2, 0.8)),
        "yaw_freq": float(rng.uniform(0.2, 0.8)),
        "yaw_phase": float(rng.uniform(-np.pi, np.pi)),
        "yaw_rate": float(rng.uniform(-0.3, 0.3)),
    }
    params["amp"][2] = (0.2 * np.array(params["amp"][2])).tolist()
    if kind in ("hover", "straight"):
        params["amp"] = np.zeros((3, 2)).tolist()
        params.update(yaw_amp=0.0, yaw_rate=0.0)
        if kind == "hover":
            params["drift"] = [0.0, 0.0, 0.0]
    if kind == "vertical":
        params["amp"][0] = [0.0, 0.0]
        params["amp"][1] = [0.0, 0.0]
    t = np.arange(round(duration / dt) + 1) * dt
    p, v, a, r = analytic(t, params)
    w, alpha = rotation_derivatives(t, params)
    position_std = float(rng.uniform(0.08, 0.2))
    attitude_std = float(rng.uniform(0.025, 0.07))
    mp = p + rng.normal(0, position_std, p.shape)
    mr = r @ np.array([exp(x) for x in rng.normal(0, attitude_std, p.shape)])
    mq = np.array([quaternion(x) for x in mr])
    q = np.array([quaternion(x) for x in r])
    return {
        "t": t,
        "poses": np.column_stack((mp, mq)),
        "p": p,
        "v": v,
        "a": a,
        "q": q,
        "w": w,
        "alpha": alpha,
    }, dict(
        seed=seed,
        kind=kind,
        params=params,
        position_std=position_std,
        attitude_std=attitude_std,
    )


def generate(path, seed=20261201, counts=(32, 8, 8, 8), duration=20.0):
    path = Path(path)
    path.mkdir(parents=True, exist_ok=False)
    manifest = {"seed": seed, "dt": 0.02, "duration": duration, "flights": {}}
    # Nonoverlapping numeric seeds and independently randomized flight parameters.
    for split, offset, count, freq in zip(
        ["train", "val", "test", "ood"],
        [0, 1000, 2000, 3000],
        counts,
        [(0.2, 1.2), (0.2, 1.2), (0.2, 1.2), (1.4, 2.0)],
    ):
        (path / split).mkdir()
        for i in range(count):
            kind = [
                "hover",
                "straight",
                "vertical",
                "mixed",
                "mixed",
                "mixed",
                "mixed",
                "mixed",
            ][i % 8]
            data, metadata = generate_flight(
                seed + offset + i, freq, duration, kind=kind
            )
            filename = f"{split}/{i:02d}_{kind}.npz"
            np.savez_compressed(path / filename, **data)
            metadata["sha256"] = hashlib.sha256(
                (path / filename).read_bytes()
            ).hexdigest()
            manifest["flights"][filename] = metadata
    (path / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")


def validate_manifest(directory):
    """Verify split membership, bytes and uniqueness before constructing windows."""
    directory = Path(directory)
    manifest = json.loads((directory / "manifest.json").read_text())
    actual = {
        str(p.relative_to(directory))
        for split in ("train", "val", "test", "ood")
        for p in (directory / split).glob("*.npz")
    }
    if actual != set(manifest["flights"]):
        raise ValueError("Manifest flight membership differs from data directories")
    hashes = []
    for name, metadata in manifest["flights"].items():
        digest = hashlib.sha256((directory / name).read_bytes()).hexdigest()
        if digest != metadata["sha256"]:
            raise ValueError(f"Flight SHA256 differs: {name}")
        hashes.append(digest)
    if len(hashes) != len(set(hashes)):
        raise ValueError("Repeated flight content across splits")
    return manifest


def load_flight(path):
    with np.load(path, allow_pickle=False) as f:
        result = {k: f[k] for k in f.files}
    required = {"t", "poses", "p", "v", "a", "q", "w", "alpha"}
    if not required <= set(result):
        raise ValueError("Missing flight arrays")
    t = result["t"]
    n = len(t)
    if t.ndim != 1 or n < 5 or not np.isfinite(t).all() or not np.all(np.diff(t) > 0):
        raise ValueError("Invalid flight timestamps")
    for name in required - {"t"}:
        width = 7 if name == "poses" else 4 if name == "q" else 3
        if result[name].shape != (n, width) or not np.isfinite(result[name]).all():
            raise ValueError(f"Invalid flight array: {name}")
    if np.any(np.linalg.norm(result["poses"][:, 3:], axis=1) < 1e-8) or np.any(
        np.linalg.norm(result["q"], axis=1) < 1e-8
    ):
        raise ValueError("Zero flight quaternion")
    return result


def targets(poses, flight, indices):
    rows = []
    for window, i in zip(poses, indices):
        r = matrix(window[-1, 3:])
        tr = matrix(flight["q"][i])
        rows.append(
            np.r_[
                flight["p"][i] - window[-1, :3],
                log(r.T @ tr),
                flight["v"][i],
                flight["a"][i],
                flight["w"][i],
                flight["alpha"][i],
            ]
        )
    return np.array(rows, dtype=np.float32)


class Windows(Dataset):
    def __init__(self, path, config, stride=5):
        self.config = config
        self.records = []
        self.hashes = {}
        features, baseline, labels = [], [], []
        for p in sorted(Path(path).glob("*.npz")):
            flight = load_flight(p)
            if not np.allclose(np.diff(flight["t"]), config.dt, rtol=1e-5, atol=1e-8):
                raise ValueError(
                    "Offline differentiation windows require the configured dt"
                )
            self.hashes[p.name] = hashlib.sha256(p.read_bytes()).hexdigest()
            indices = np.arange(config.history - 1, len(flight["t"]), stride)
            windows = [flight["poses"][i - config.history + 1 : i + 1] for i in indices]
            for window, i in zip(windows, indices):
                f, b = encode_window(window, config)
                features.append(f)
                baseline.append(b)
                self.records.append((p.name, int(i)))
            labels.extend(targets(windows, flight, indices))
        if not features:
            raise ValueError("No complete derivative windows")
        self.features = torch.from_numpy(np.array(features))
        self.baseline = torch.from_numpy(np.array(baseline))
        self.labels = torch.from_numpy(np.array(labels))

    def __len__(self):
        return len(self.labels)

    def __getitem__(self, index):
        return self.features[index], self.baseline[index], self.labels[index]

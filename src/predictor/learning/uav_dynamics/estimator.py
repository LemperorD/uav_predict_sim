"""16-error-state EKF + causal recursive identification of latent input dynamics.

No measured velocity, angular rate, acceleration, motor input or truth is consumed.
Without supplied inertia ratios, the rotational latent variable is effective
angular acceleration, NOT separately identifiable physical torque.
"""
from dataclasses import dataclass
import math

import numpy as np

from .geometry import exp, log, matrix, quaternion, skew


@dataclass
class Config:
    gravity: float = 9.8
    position_std: float = 0.15
    attitude_std: float = 0.05
    thrust_rw: float = 0.5  # random-walk diffusion, (m/s²)/sqrt(s)
    torque_rw: float = 0.15  # (rad/s²)/sqrt(s)
    velocity_rw: float = 0.05
    omega_rw: float = 0.05
    warmup: float = 3.0
    max_gap: float = 0.25
    integration_step: float = 0.02
    identification_step: float = 0.1
    forgetting: float = 0.995
    inertia_ratio: tuple | None = None  # assumed diagonal J, arbitrary common scale

    def __post_init__(self):
        positive = [
            self.gravity,
            self.position_std,
            self.attitude_std,
            self.thrust_rw,
            self.torque_rw,
            self.velocity_rw,
            self.omega_rw,
            self.max_gap,
            self.integration_step,
            self.identification_step,
        ]
        if not np.isfinite(positive).all() or min(positive) <= 0:
            raise ValueError("Noise scales and time steps must be positive and finite")
        if (
            not np.isfinite(self.warmup)
            or self.warmup < 0
            or not 0 < self.forgetting <= 1
        ):
            raise ValueError("Invalid warmup/forgetting")
        if self.inertia_ratio is not None:
            j = np.asarray(self.inertia_ratio, dtype=float)
            if (
                j.shape != (3,)
                or not np.isfinite(j).all()
                or min(j) <= 0
                or 2 * max(j) > sum(j) + 1e-10
            ):
                raise ValueError("Inertia must be a positive physical diagonal triple")


class InputRelation:
    """RLS VAR(1), z[k+1]=A z[k], z=[c-g, rotational input].

    This identifies predictive association of filtered latent inputs, not rotor
    allocation or causal aerodynamic coefficients. Identity is the ridge prior.
    Predictions use a singular-value bound <=1 to avoid explosive open-loop VAR.
    """

    def __init__(self, forgetting):
        self.forgetting = forgetting
        self.a = np.eye(4)
        self.p = np.eye(4) * 10
        self.previous = None
        self.count = 0

    def update(self, z):
        z = np.asarray(z).copy()
        if self.previous is not None:
            x = self.previous
            px = self.p @ x
            gain = px / (self.forgetting + x @ px)
            self.a += np.outer(z - self.a @ x, gain)
            self.p = (self.p - np.outer(gain, x @ self.p)) / self.forgetting
            self.p = 0.5 * (self.p + self.p.T)
            self.count += 1
        self.previous = z

    def transition(self):
        u, s, vt = np.linalg.svd(self.a)
        return (u * np.minimum(s, 1.0)) @ vt


class DynamicsEstimator:
    """Call update(t, xyz, wxyz), then estimate()/predict(step, count).

    Gap >max_gap clears filter and identified relation; duplicate/reversed stamps
    are rejected before mutation. Forecasts do not change the online estimator.
    """

    def __init__(self, config=None):
        self.config = config or Config()
        self.reset()

    def reset(self):
        self.time = self.start = self.relation_time = None
        self.p = np.zeros(3)
        self.v = np.zeros(3)
        self.r = np.eye(3)
        self.omega = np.zeros(3)
        self.c = self.config.gravity
        self.u = np.zeros(3)
        self.cov = np.diag(
            [0.15 ** 2] * 3
            + [4.0] * 3
            + [0.05 ** 2] * 3
            + [1.0] * 3
            + [4.0]
            + [1.0] * 3
        )
        self.relation = InputRelation(self.config.forgetting)

    @property
    def ready(self):
        return self.time is not None and self.time - self.start >= self.config.warmup

    def coupling(self, w):
        j = self.config.inertia_ratio
        return np.zeros(3) if j is None else -np.cross(w, np.asarray(j) * w) / j

    def _advance(self, dt):
        # Right attitude error: R_true = R_nom Exp(delta_theta).
        r, w = self.r.copy(), self.omega.copy()
        alpha = self.u + self.coupling(w)
        mid = r @ exp(0.5 * dt * w + 0.125 * dt * dt * alpha)
        acceleration = self.c * mid[:, 2] - [0, 0, self.config.gravity]
        self.p += dt * self.v + 0.5 * dt * dt * acceleration
        self.v += dt * acceleration
        self.r = r @ exp(dt * (w + 0.5 * dt * alpha))
        self.omega += dt * (self.u + self.coupling(w + 0.5 * dt * alpha))
        f = np.zeros((16, 16))
        f[0:3, 3:6] = np.eye(3)
        f[3:6, 6:9] = -self.c * r @ skew([0, 0, 1])
        f[3:6, 12] = r[:, 2]
        f[6:9, 6:9] = -skew(w)
        f[6:9, 9:12] = np.eye(3)
        if self.config.inertia_ratio is not None:
            j = np.asarray(self.config.inertia_ratio)
            f[9:12, 9:12] = (skew(j * w) - skew(w) @ np.diag(j)) / j[:, None]
        f[9:12, 13:16] = np.eye(3)
        phi = np.eye(16) + dt * f + 0.5 * dt * dt * f @ f
        q = np.diag(
            [0.0] * 3
            + [self.config.velocity_rw ** 2] * 3
            + [0.0] * 3
            + [self.config.omega_rw ** 2] * 3
            + [self.config.thrust_rw ** 2]
            + [self.config.torque_rw ** 2] * 3
        )
        # Approximate continuous noise integral with midpoint mapping.
        b = np.eye(16) + 0.5 * dt * f
        self.cov = phi @ self.cov @ phi.T + dt * b @ q @ b.T

    def update(self, timestamp, position, orientation):
        pos, q = np.asarray(position, dtype=float), np.asarray(orientation, dtype=float)
        if (
            pos.shape != (3,)
            or q.shape != (4,)
            or not np.isfinite(np.r_[timestamp, pos, q]).all()
            or np.linalg.norm(q) < 1e-8
        ):
            raise ValueError("Invalid timestamp/position/quaternion")
        if self.time is not None and timestamp <= self.time:
            raise ValueError("Timestamps must strictly increase")
        if self.time is not None and timestamp - self.time > self.config.max_gap:
            self.reset()
        observed = matrix(q)
        if self.time is None:
            self.time = self.start = self.relation_time = float(timestamp)
            self.p, self.r = pos.copy(), observed
            self.cov[0:3, 0:3] = np.eye(3) * self.config.position_std ** 2
            self.cov[6:9, 6:9] = np.eye(3) * self.config.attitude_std ** 2
            return self.ready
        dt = timestamp - self.time
        count = max(1, math.ceil(dt / self.config.integration_step))
        for _ in range(count):
            self._advance(dt / count)
        residual = np.r_[pos - self.p, log(self.r.T @ observed)]
        h = np.zeros((6, 16))
        h[:3, :3] = np.eye(3)
        h[3:, 6:9] = np.eye(3)
        noise = np.diag(
            [self.config.position_std ** 2] * 3 + [self.config.attitude_std ** 2] * 3
        )
        k = np.linalg.solve(h @ self.cov @ h.T + noise, h @ self.cov).T
        dx = k @ residual
        self.p += dx[:3]
        self.v += dx[3:6]
        self.r = self.r @ exp(dx[6:9])
        self.omega += dx[9:12]
        self.c += dx[12]
        self.u += dx[13:16]
        ikh = np.eye(16) - k @ h
        self.cov = ikh @ self.cov @ ikh.T + k @ noise @ k.T  # Joseph form
        reset = np.eye(16)
        reset[6:9, 6:9] -= 0.5 * skew(dx[6:9])
        self.cov = reset @ self.cov @ reset.T
        self.cov = 0.5 * (self.cov + self.cov.T)
        # Physical feasibility projection. Covariance is a local approximation.
        self.c = float(np.clip(self.c, 0.0, 3 * self.config.gravity))
        self.u = np.clip(self.u, -20.0, 20.0)
        self.time = float(timestamp)
        if (
            self.ready
            and timestamp - self.relation_time >= self.config.identification_step - 1e-8
        ):
            # Do not identify across irregular grids or missing relation samples.
            if timestamp - self.relation_time > 1.5 * self.config.identification_step:
                self.relation.previous = None
            self.relation.update(np.r_[self.c - self.config.gravity, self.u])
            self.relation_time = timestamp
        return self.ready

    def estimate(self):
        if self.time is None:
            raise ValueError("No pose observations")
        return dict(
            timestamp=self.time,
            position=self.p.copy(),
            velocity=self.v.copy(),
            quaternion=quaternion(self.r),
            omega=self.omega.copy(),
            specific_thrust=self.c,
            rotational_input=self.u.copy(),
            angular_acceleration=self.u + self.coupling(self.omega),
            rotational_input_kind="effective_angular_acceleration"
            if self.config.inertia_ratio is None
            else "conditional_J_inverse_tau",
            input_std=np.sqrt(np.maximum(np.diag(self.cov)[12:16], 0)),
            relation=self.relation.a.copy(),
            relation_samples=self.relation.count,
        )

    def predict(self, step=0.1, count=10, mode="identified"):
        if not self.ready:
            raise ValueError("Insufficient pose history")
        if (
            not np.isfinite(step)
            or step <= 0
            or not isinstance(count, int)
            or not 1 <= count <= 10000
            or step * count > 60
        ):
            raise ValueError("Invalid forecast horizon (maximum 60 s)")
        if mode not in ("identified", "constant", "zero_torque", "CV", "CA"):
            raise ValueError("Unknown forecast mode")
        p, v, r, w = self.p.copy(), self.v.copy(), self.r.copy(), self.omega.copy()
        z = np.r_[self.c - self.config.gravity, self.u]
        a0 = self.c * self.r[:, 2] - [0, 0, self.config.gravity]
        # Fixed identification grid; calls with different forecast steps use the
        # same latent transition times rather than applying A once per substep.
        a = self.relation.transition() if self.relation.count >= 20 else np.eye(4)
        elapsed, next_control = 0.0, self.config.identification_step
        positions, rotations = [], []
        for _ in range(count):
            target = elapsed + step
            while elapsed < target - 1e-10:
                dt = min(
                    self.config.integration_step,
                    target - elapsed,
                    next_control - elapsed,
                )
                if dt <= 1e-10:
                    if mode == "identified":
                        z = a @ z
                    z[0] = np.clip(z[0], -self.config.gravity, 2 * self.config.gravity)
                    z[1:] = np.clip(z[1:], -20, 20)
                    next_control += self.config.identification_step
                    continue
                u = np.zeros(3) if mode == "zero_torque" else z[1:]
                alpha = u + self.coupling(w)
                mid = r @ exp(0.5 * dt * w + 0.125 * dt * dt * alpha)
                acceleration = (self.config.gravity + z[0]) * mid[:, 2] - [
                    0,
                    0,
                    self.config.gravity,
                ]
                if mode == "CV":
                    acceleration = np.zeros(3)
                if mode == "CA":
                    acceleration = a0
                p += dt * v + 0.5 * dt * dt * acceleration
                v += dt * acceleration
                r = r @ exp(dt * (w + 0.5 * dt * alpha))
                w += dt * (u + self.coupling(w + 0.5 * dt * alpha))
                elapsed += dt
            positions.append(p.copy())
            rotations.append(quaternion(r))
        return {"position": np.array(positions), "quaternion": np.array(rotations)}

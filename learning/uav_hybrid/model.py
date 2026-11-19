"""Z-up, body-to-world rotations; inputs contain measured pose history only."""
from dataclasses import asdict, dataclass

import torch
from torch import nn


@dataclass
class Config:
    history: int = 20
    horizon: int = 10
    dt: float = .1
    hidden: int = 48
    gravity: float = 9.8
    max_thrust: float = 24.5  # T/m, m/s²; not thrust in N
    max_rate: float = 2.0  # per body axis, rad/s
    max_residual: float = 2.0  # per world axis, m/s²
    fit_points: int = 10
    sampling_tolerance: float = .2  # fraction of dt for causal grid selection

    def __post_init__(self):
        if not 3 <= self.fit_points <= self.history or self.horizon < 1 or self.hidden < 1:
            raise ValueError('Invalid history, horizon, fit_points or hidden size')
        if not 0 <= self.sampling_tolerance <= .5:
            raise ValueError('Sampling tolerance must be in [0,.5]')
        for value in (self.dt, self.gravity, self.max_thrust, self.max_rate, self.max_residual):
            if not torch.isfinite(torch.tensor(value)) or value <= 0:
                raise ValueError('Physical/time parameters must be positive and finite')


def quaternion_matrix(q):
    """wxyz quaternion -> rotation, invariant to quaternion sign."""
    q = q / torch.linalg.vector_norm(q, dim=-1, keepdim=True).clamp_min(1e-12)
    w, x, y, z = q.unbind(-1)
    return torch.stack((1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w),
                        2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w),
                        2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)), -1).reshape(*q.shape[:-1], 3, 3)


def so3_exp(vector):
    """Rodrigues with analytic sinc limits, including finite gradients at zero."""
    x, y, z = vector.unbind(-1)
    o = torch.zeros_like(x)
    skew = torch.stack((o, -z, y, z, o, -x, -y, x, o), -1).reshape(*vector.shape[:-1], 3, 3)
    angle = torch.linalg.vector_norm(vector, dim=-1)
    a = torch.sinc(angle / torch.pi)[..., None, None]
    b = (.5 * torch.sinc(angle / (2*torch.pi))**2)[..., None, None]
    return torch.eye(3, device=vector.device, dtype=vector.dtype) + a*skew + b*(skew@skew)


def prepare(history, config):
    """history [B,H,7]: measured xyz,wxyz. No labels/observed velocity."""
    c = config
    if history.ndim != 3 or history.shape[1:] != (c.history, 7):
        raise ValueError('Expected [batch,history,7] pose tensor')
    if not torch.isfinite(history).all() or (history[..., 3:].norm(dim=-1) < 1e-8).any():
        raise ValueError('Nonfinite pose or zero quaternion')
    position = history[..., :3]
    rotation = quaternion_matrix(history[..., 3:])
    # Causal least squares on the final second of the already observed history.
    times = torch.arange(1-c.fit_points, 1, device=history.device, dtype=history.dtype)*c.dt
    design = torch.stack((torch.ones_like(times), times, .5*times**2), -1)
    coefficients = torch.linalg.pinv(design) @ (position[:, -c.fit_points:] - position[:, -1:])
    p = position[:, -1] + coefficients[:, 0]
    v, a = coefficients[:, 1], coefficients[:, 2]
    gravity = history.new_tensor([0, 0, c.gravity])
    thrust = ((a+gravity)*rotation[:, -1, :, 2]).sum(-1).clamp(.1, c.max_thrust-.1)
    # Fixed physical scaling; no fit to val/test. Six rotation entries avoid q/-q discontinuity.
    features = torch.cat(((position-position[:, -1:])/5,
                          rotation[..., :2].flatten(-2)), -1)
    return features, p, v, a, rotation[:, -1], thrust


def integrate(p, v, rotation, thrust, rate, residual, config):
    """Exact constant-acceleration p/v update; midpoint attitude per dt."""
    positions, velocities, rotations, accelerations = [], [], [], []
    gravity = p.new_tensor([0, 0, config.gravity])
    for i in range(config.horizon):
        half = so3_exp(.5*config.dt*rate[:, i])
        midpoint = rotation @ half
        a = thrust[:, i, None]*midpoint[..., 2] - gravity + residual[:, i]
        p = p + config.dt*v + .5*config.dt**2*a
        v = v + config.dt*a
        rotation = midpoint @ half
        positions.append(p); velocities.append(v); rotations.append(rotation); accelerations.append(a)
    return {'position': torch.stack(positions, 1), 'velocity': torch.stack(velocities, 1),
            'rotation': torch.stack(rotations, 1), 'acceleration': torch.stack(accelerations, 1),
            'thrust': thrust, 'rate': rate, 'residual': residual}


class Forecaster(nn.Module):
    def __init__(self, config=None, kind='hybrid'):
        super().__init__()
        if kind not in ('hybrid', 'gru', 'gru_position'):
            raise ValueError('Unknown model kind')
        self.config, self.kind = config or Config(), kind
        self.encoder = nn.GRU(9, self.config.hidden, batch_first=True)
        self.head = nn.Linear(self.config.hidden, self.config.horizon*(7 if kind == 'hybrid' else 3))
        nn.init.zeros_(self.head.weight); nn.init.zeros_(self.head.bias)

    def forward(self, history):
        c = self.config
        features, p, v, _, rotation, c0 = prepare(history, c)
        if self.kind == 'gru_position':
            features = torch.cat((features[..., :3], torch.zeros_like(features[..., 3:])), -1)
        _, encoded = self.encoder(features)
        raw = self.head(encoded[-1]).reshape(-1, c.horizon, 7 if self.kind == 'hybrid' else 3)
        if self.kind in ('gru', 'gru_position'):
            times = torch.arange(1, c.horizon+1, device=p.device, dtype=p.dtype)*c.dt
            # CV skip for a fair initialization; no force or rotation constraint.
            return {'position': p[:, None]+times[None, :, None]*v[:, None]+.5*times[None, :, None]**2*raw}
        logit = torch.logit(c0/c.max_thrust)
        thrust = c.max_thrust*torch.sigmoid(logit[:, None]+raw[..., 0])
        rate = c.max_rate*torch.tanh(raw[..., 1:4])
        residual = c.max_residual*torch.tanh(raw[..., 4:7])
        return integrate(p, v, rotation, thrust, rate, residual, c)


def objective(output, target, regularization=.01, dt=.1):
    fit = (output['position']-target).square().mean()
    if 'residual' not in output:
        return fit
    # Residual can explain simulator attitude mismatch; avoid unrestricted bypass of physics.
    slack = output['residual'].square().mean()
    jerk = torch.diff(output['acceleration'], dim=1)/dt
    smooth = jerk.square().mean() if jerk.numel() else fit*0
    return fit + regularization*(slack + .01*smooth)


@torch.no_grad()
def baselines(history, config):
    _, p, v, a, rotation, thrust = prepare(history, config)
    times = torch.arange(1, config.horizon+1, device=p.device, dtype=p.dtype)*config.dt
    cv = p[:, None] + times[None, :, None]*v[:, None]
    axis = rotation[..., 2]
    gravity = p.new_tensor([0, 0, config.gravity])
    return {'CV': cv, 'CA': cv+.5*times[None, :, None]**2*a[:, None],
            'PoseGravity': cv+.5*times[None, :, None]**2*(config.gravity*axis-gravity)[:, None],
            'PoseThrust': cv+.5*times[None, :, None]**2*(thrust[:, None]*axis-gravity)[:, None]}


def save_model(path, model, metadata):
    torch.save({'config': asdict(model.config), 'kind': model.kind,
                'state_dict': model.state_dict(), 'metadata': metadata}, path)


def load_model(path):
    checkpoint = torch.load(path, map_location='cpu', weights_only=True)
    model = Forecaster(Config(**checkpoint['config']), checkpoint['kind'])
    model.load_state_dict(checkpoint['state_dict'])
    return model.eval()

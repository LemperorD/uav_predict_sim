"""Position, velocity and acceleration features used by LIMM."""
import torch


def features(positions, dt):
    velocity = positions.diff(dim=-2)/dt
    return positions, velocity, velocity.diff(dim=-2)/dt


def future_features(history, future, dt):
    # Boundary acceleration uses the last *historical* finite-difference velocity.
    joined = torch.cat([history[:, -2:], future], dim=1)
    velocity = joined.diff(dim=1)/dt
    return future, velocity[:, 1:], velocity.diff(dim=1)/dt

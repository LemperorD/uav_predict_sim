"""Observed-pose-only streaming API for learned current-state derivatives."""
from collections import deque
import numpy as np
import torch

from .model import decode_estimate, encode_window, load_model


class StreamingDifferentiator:
    def __init__(self, model):
        self.model = model.eval()
        self.history = deque(maxlen=model.config.history)
        self.reset()

    @classmethod
    def from_checkpoint(cls, path):
        return cls(load_model(path)[0])

    def reset(self):
        self.history.clear()
        self.timestamp = self.last_received = self.next_sample = None

    @property
    def ready(self):
        return len(self.history) == self.model.config.history

    def update(self, timestamp, position, quaternion):
        pose = np.asarray([*position, *quaternion], dtype=np.float64)
        if (
            pose.shape != (7,)
            or not np.isfinite(np.r_[timestamp, pose]).all()
            or np.linalg.norm(pose[3:]) < 1e-8
        ):
            raise ValueError("Invalid timestamp/pose")
        if self.last_received is not None and timestamp <= self.last_received:
            raise ValueError("Timestamps must strictly increase")
        c = self.model.config
        self.last_received = float(timestamp)
        if self.next_sample is None:
            self.next_sample = timestamp
        if timestamp < self.next_sample - 1e-8:
            return False
        if timestamp - self.next_sample > c.tolerance * c.dt + 1e-8:
            self.history.clear()
            self.next_sample = timestamp
        self.history.append(pose.copy())
        self.timestamp = float(timestamp)
        self.next_sample += c.dt
        return True

    @torch.inference_mode()
    def estimate(self):
        if not self.ready:
            raise ValueError("Insufficient pose history")
        poses = np.array(self.history)
        features, base = encode_window(poses, self.model.config)
        values = self.model(
            torch.from_numpy(features)[None], torch.from_numpy(base)[None]
        )[0].numpy()
        if not np.isfinite(values).all():
            raise FloatingPointError("Nonfinite learned derivatives")
        return {
            "timestamp": self.timestamp,
            **decode_estimate(poses, values, self.model.config.gravity),
        }

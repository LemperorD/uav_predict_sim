"""Causal online sampling shared by ROS and offline clients."""
from collections import deque

import numpy as np
import torch

from .model import load_model


class StreamingPredictor:
    def __init__(self, model):
        self.model = model.eval()
        self.history = deque(maxlen=model.config.history)
        self.reset()

    @classmethod
    def from_checkpoint(cls, path):
        return cls(load_model(path))

    def reset(self):
        self.history.clear()
        self.last_received = None
        self.next_sample = None
        self.timestamp = None

    @property
    def ready(self):
        return len(self.history) == self.model.config.history

    def update(self, timestamp, position, quaternion):
        """Consume high-rate poses. Return True only when a new grid sample is used.

        Gap/jitter >tolerance*dt restarts warmup. Out-of-order messages are rejected.
        Input must already share a world frame and wxyz convention.
        """
        pose = np.asarray([*position,*quaternion],dtype=np.float32)
        if pose.shape != (7,) or not np.isfinite(pose).all() or not np.isfinite(timestamp) or np.linalg.norm(pose[3:])<1e-8:
            raise ValueError('Invalid timestamp/pose/quaternion')
        if self.last_received is not None and timestamp <= self.last_received:
            raise ValueError('Timestamps must strictly increase')
        self.last_received = timestamp
        if self.next_sample is None:
            self.next_sample = timestamp
        if timestamp < self.next_sample-1e-7:
            return False
        dt = self.model.config.dt
        if timestamp-self.next_sample > self.model.config.sampling_tolerance*dt:
            self.history.clear()
            self.next_sample = timestamp
        self.history.append(pose.copy())
        self.timestamp = timestamp
        self.next_sample += dt
        return True

    @torch.no_grad()
    def predict(self):
        if not self.ready:
            raise ValueError('Insufficient pose history')
        h = torch.from_numpy(np.stack(self.history)).unsqueeze(0)
        return self.model(h)['position'][0].numpy()

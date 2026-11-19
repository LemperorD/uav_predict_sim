"""Strict pose CSV IO and flight-level datasets, compatible with simulator samples.csv."""
import hashlib
from pathlib import Path

import numpy as np
import torch
from torch.utils.data import Dataset

POSE_COLUMNS = ['measurement_'+a for a in ('x','y','z')] + ['measurement_q'+a for a in ('w','x','y','z')]
TRUTH_COLUMNS = ['truth_'+a for a in ('x','y','z')]


def read_flight(path, config, require_truth=True):
    data = np.genfromtxt(path, delimiter=',', names=True, ndmin=1)
    required = ['t']+POSE_COLUMNS+(TRUTH_COLUMNS if require_truth else [])
    if not set(required) <= set(data.dtype.names or []):
        raise ValueError(f'{path}: missing required columns {required}')
    time = np.asarray(data['t'])
    pose = np.column_stack([data[k] for k in POSE_COLUMNS])
    truth = np.column_stack([data[k] for k in TRUTH_COLUMNS]) if require_truth else None
    if len(time) < config.history or not np.all(np.isfinite(time)) or not np.all(np.diff(time)>0):
        raise ValueError(f'{path}: invalid timestamps or too short')
    if not np.isfinite(pose).all() or np.any(np.linalg.norm(pose[:, 3:], axis=1)<1e-8):
        raise ValueError(f'{path}: invalid observed pose')
    if truth is not None and not np.isfinite(truth).all():
        raise ValueError(f'{path}: invalid truth')
    # Causal grid selection: first received observation at/after each grid instant.
    # No interpolation from the right endpoint. Permit <=20% sampling jitter by default.
    indices, next_time = [], time[0]
    for i, t in enumerate(time):
        if t < next_time-1e-7:
            continue
        if abs(t-next_time)>config.dt*config.sampling_tolerance:
            raise ValueError(f'{path}: sampling gap/jitter exceeds configured tolerance; split the flight')
        indices.append(i); next_time += config.dt
    indices = np.asarray(indices)
    return time[indices], pose[indices].astype(np.float32), None if truth is None else truth[indices].astype(np.float32)


class Flights(Dataset):
    def __init__(self, directory, config, stride=5):
        source = Path(directory)
        self.paths = [source] if source.is_file() else sorted(source.glob('*.csv'))
        if not self.paths:
            raise ValueError(f'No flights in {directory}')
        self.items, self.flight_ids, self.origins = [], [], []
        self.hashes = {}
        for path in self.paths:
            self.hashes[path.name] = hashlib.sha256(path.read_bytes()).hexdigest()
            time, pose, truth = read_flight(path, config)
            count_before = len(self.items)
            for end in range(config.history, len(time)-config.horizon+1, stride):
                self.items.append((torch.from_numpy(pose[end-config.history:end].copy()),
                                   torch.from_numpy(truth[end:end+config.horizon].copy())))
                self.flight_ids.append(path.stem); self.origins.append(float(time[end-1]))
            if len(self.items) == count_before:
                raise ValueError(f'{path}: no complete history/forecast window')

    def __len__(self):
        return len(self.items)

    def __getitem__(self, i):
        return self.items[i]

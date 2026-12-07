"""Windows are constructed only after splitting complete independent flights."""
import hashlib
from pathlib import Path

import numpy as np

INPUT_STEP = .02
STEP = .1
HISTORY = 31
COUNT = 20
HISTORY_SECONDS = (HISTORY - 1) * STEP
SAMPLE_INTERVAL = round(STEP / INPUT_STEP)
HISTORY_SAMPLES = (HISTORY - 1) * SAMPLE_INTERVAL + 1


def forecast_origins(sample_count):
    return range(HISTORY_SAMPLES - 1, sample_count - COUNT * SAMPLE_INTERVAL, 10)


def load_splits(root, names, include_index=False):
    seen = {}
    for name in names:
        windows, positions, rotations, flights = [], [], [], []
        sources, origins = [], []
        for path in sorted((Path(root) / name).glob("*.npz")):
            with np.load(path) as data:
                time, pose, truth, rotation = (data[key] for key in ("t", "pose", "truth", "rotation"))
            if (time.ndim != 1 or pose.shape != (len(time), 7) or truth.shape != (len(time), 3) or
                rotation.shape != (len(time), 3, 3) or not np.allclose(np.diff(time), INPUT_STEP) or
                not all(np.isfinite(value).all() for value in (time, pose, truth, rotation)) or
                np.any(np.linalg.norm(pose[:, 3:], axis=1) < 1e-12)):
                raise ValueError(f"Invalid flight data in {path}")
            flight = hashlib.sha256(truth.tobytes()).hexdigest()
            if seen.setdefault(flight, name) != name:
                raise ValueError(f"One flight is present in multiple splits: {path}")
            for end in forecast_origins(len(time)):
                future = slice(end + SAMPLE_INTERVAL, end + COUNT * SAMPLE_INTERVAL + 1, SAMPLE_INTERVAL)
                windows.append(pose[end - HISTORY_SAMPLES + 1:end + 1])
                positions.append(truth[future])
                rotations.append(rotation[future])
                flights.append(flight)
                if include_index:
                    sources.append(path.stem)
                    origins.append(time[end])
        if not windows:
            raise ValueError(f"No complete {name} windows in {root}")
        data = np.stack(windows), np.stack(positions), np.stack(rotations), np.asarray(flights)
        if include_index:
            data += ({"source": np.asarray(sources), "origin_s": np.asarray(origins)},)
        yield data

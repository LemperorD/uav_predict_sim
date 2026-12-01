"""Export current derivatives from observed-pose CSV using a trained checkpoint."""
import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np
import torch

from uav_dynamics import Config as DynamicsConfig
from .runtime import StreamingDifferentiator


def differentiate(checkpoint, samples, output, inertia_ratio=None):
    """Write an exclusive output directory; truth/velocity CSV columns are ignored."""
    output = Path(output)
    if output.exists():
        raise FileExistsError(output)
    data = np.genfromtxt(samples, delimiter=",", names=True, ndmin=1)
    names = (
        ["t"]
        + ["measurement_" + a for a in "xyz"]
        + ["measurement_q" + a for a in "wxyz"]
    )
    if not set(names) <= set(data.dtype.names or []):
        raise ValueError("Missing timestamp/observed-pose CSV columns")
    selected = np.column_stack([data[n] for n in names])
    if not np.isfinite(selected).all() or np.any(np.diff(selected[:, 0]) <= 0):
        raise ValueError("Nonfinite poses or nonincreasing timestamps")
    j = None if inertia_ratio is None else np.asarray(inertia_ratio, dtype=float)
    DynamicsConfig(inertia_ratio=None if j is None else tuple(j))
    torch.set_num_threads(1)
    stream = StreamingDifferentiator.from_checkpoint(checkpoint)
    rows = []
    for t, *pose in selected:
        if not stream.update(t, pose[:3], pose[3:]) or not stream.ready:
            continue
        s = stream.estimate()
        u = s["angular_acceleration"]
        if j is not None:
            u = u + np.cross(s["omega"], j * s["omega"]) / j
        rows.append(
            [
                s["timestamp"],
                *s["position"],
                *s["quaternion"],
                *s["velocity"],
                *s["acceleration"],
                *s["omega"],
                *s["angular_acceleration"],
                s["specific_thrust"],
                *u,
                *s["perpendicular_force_residual"],
            ]
        )
    if not rows:
        raise ValueError(
            "No complete history windows; check dt, gaps and sampling jitter tolerance"
        )
    output.mkdir(parents=True)
    columns = (
        ["t"] + ["estimate_" + a for a in "xyz"] + ["estimate_q" + a for a in "wxyz"]
    )
    columns += [
        "estimate_" + prefix + a
        for prefix in ["v", "a", "omega_", "alpha_"]
        for a in "xyz"
    ]
    columns += (
        ["specific_thrust"]
        + ["rotational_input_" + a for a in "xyz"]
        + ["perpendicular_force_" + a for a in "xyz"]
    )
    with (output / "derivatives.csv").open("x", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(columns)
        writer.writerows(rows)
    meta = {
        "samples": str(Path(samples).resolve()),
        "observations": len(selected),
        "estimates": len(rows),
        "checkpoint": str(Path(checkpoint).resolve()),
        "source_sha256": hashlib.sha256(Path(samples).read_bytes()).hexdigest(),
        "checkpoint_sha256": hashlib.sha256(Path(checkpoint).read_bytes()).hexdigest(),
        "rotational_input_kind": "effective_angular_acceleration"
        if j is None
        else "conditional_J_inverse_tau",
        "inertia_ratio": None if j is None else j.tolist(),
        "sampling_dt": stream.model.config.dt,
        "note": "Causal current-state estimates; no truth columns consumed. Thrust is an unbounded projection, not a direct sensor reading.",
    }
    (output / "metadata.json").write_text(json.dumps(meta, indent=2) + "\n")
    return meta


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--checkpoint", type=Path, required=True)
    p.add_argument("--samples", type=Path, required=True)
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--inertia-ratio", type=float, nargs=3)
    a = p.parse_args()
    print(
        json.dumps(
            differentiate(a.checkpoint, a.samples, a.output, a.inertia_ratio), indent=2
        )
    )


if __name__ == "__main__":
    main()

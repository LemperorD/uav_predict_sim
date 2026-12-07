#!/usr/bin/env python3
"""Unified benchmark: every predictor on the synthetic suite and on PX4 + Gazebo recordings.

Synthetic: generate a fresh generalization dataset (train/val/test/ood/unseen/noise),
then score 12 methods (cv, ca, pose_kf, dynamics, refined, intent, intent_no_trend,
gpr, dynamics_gp, refined_gp, limm, gru) on test/ood/unseen/noise with the shared
C++ replay binary.

PX4 + Gazebo: score the same method set on the recorded x500 flights through
benchmark_px4_gazebo.evaluate, and finally merge both platforms into one overview CSV.
"""

import argparse
import csv
import hashlib
import json
import os
import subprocess
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src/predictor/training"))
sys.path.insert(0, str(ROOT / "scripts"))

from uav_training.dataset import COUNT, STEP, load_splits  # noqa: E402
from uav_training.evaluation import point_metrics  # noqa: E402
from uav_training.native import replay  # noqa: E402

MODELS_DIR = ROOT / "outputs/dynamics_gp_comprehensive_20261207.7PCIGb/models"
DEFAULT_RECORDINGS = ROOT / "outputs/px4_gazebo_20261207_valid"


def refinement_settings(config):
    from benchmark_px4_gazebo import PROPAGATION_KEYS
    import yaml
    params = yaml.safe_load(config.read_text())["/**"]["ros__parameters"]
    return [params[f"dynamics_{key}"] for key in PROPAGATION_KEYS]


def build_methods(settings, models):
    methods = [("cv", "cv", None, None), ("ca", "ca", None, None),
               ("pose_kf", "pose_kf", None, None), ("dynamics", "dynamics", None, None),
               ("refined", "dynamics", None, settings),
               ("intent_no_trend", "dynamics_intent_no_trend", None, settings),
               ("intent", "dynamics_intent", None, settings)]
    for method, suffix, reference in (("gpr", ".gp", None), ("dynamics_gp", ".gp", None),
                                      ("refined_gp", ".gp", "dynamics_gp"), ("limm", ".pt", None),
                                      ("gru", ".pt", None)):
        model = models / (method + suffix)
        if not model.is_file():
            raise FileNotFoundError(model)
        methods.append((method, reference or method, model, settings if reference else None))
    return methods


def generate_dataset(data_root):
    env = dict(os.environ, PYTHONPATH=str(ROOT / "src/predictor/training"))
    subprocess.run([sys.executable, "-m", "uav_training", "generate", "--data", str(data_root),
                    "--generalization"], check=True, cwd=ROOT, env=env)


def synthetic_benchmark(data_root, splits, methods, replay_bin, output):
    manifest = json.loads((data_root / "manifest.json").read_text())["flights"]
    summary, per_flight = [], []
    for split, dataset in zip(splits, load_splits(data_root, splits, include_index=True)):
        history, target, rotations, flight, index = dataset
        groups = [np.flatnonzero(flight == key) for key in np.unique(flight)]
        for name, method, model, propagation in methods:
            prediction = replay(replay_bin, method, history, model, propagation)
            expected = 43 if name in ("gpr", "dynamics_gp", "refined_gp") else 3
            if (prediction.shape[:2] != target.shape[:2] or prediction.shape[-1] != expected
                    or not np.isfinite(prediction).all()):
                raise ValueError(f"Invalid {split}/{name} forecast shape {prediction.shape}")
            metrics, _ = point_metrics(prediction, target, rotations)
            rows = [{key: float(value[group].mean()) for key, value in metrics.items()} for group in groups]
            for group, row in zip(groups, rows):
                source = index["source"][group[0]]
                per_flight.append(dict(split=split, family=manifest[source]["family"], flight=source,
                                       method=name, windows=len(group), **row))
            summary.append(dict(split=split, method=name, flights=len(rows), windows=len(history),
                                **{key: float(np.mean([row[key] for row in rows])) for key in metrics}))
            print(f"synthetic {split}/{name}: {len(rows)} flights, {len(history)} windows", flush=True)
    write_csv(output / "comparison.csv", summary)
    write_csv(output / "per_flight.csv", per_flight)


def write_csv(path, rows):
    if not rows:
        return
    fields = list(dict.fromkeys(key for row in rows for key in row))
    with path.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def merge_overview(platforms, output):
    merged = []
    for platform, path in platforms.items():
        if not (path / "comparison.csv").is_file():
            continue
        with (path / "comparison.csv").open(newline="") as stream:
            for row in csv.DictReader(stream):
                merged.append(dict(platform=platform, **row))
    write_csv(output / "overview.csv", merged)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--replay", type=Path, default=ROOT / "build/predictor/predictor_replay")
    parser.add_argument("--refined-config", type=Path, default=ROOT / "src/predictor/config/dynamics_refined.yaml")
    parser.add_argument("--models", type=Path, default=MODELS_DIR)
    parser.add_argument("--splits", nargs="+", default=("test", "ood", "unseen", "noise"))
    parser.add_argument("--synthetic-only", action="store_true", help="skip the PX4/Gazebo stage")
    parser.add_argument("--px4-only", action="store_true", help="skip the synthetic stage")
    parser.add_argument("--recordings", type=Path, default=DEFAULT_RECORDINGS)
    parser.add_argument("--seed", type=int, default=1207)
    args = parser.parse_args()
    if not args.replay.is_file():
        parser.error(f"Replay binary missing: {args.replay}")
    args.output.mkdir(parents=True, exist_ok=False)
    settings = refinement_settings(args.refined_config)
    methods = build_methods(settings, args.models)
    platforms = {}
    provenance = {"methods": [name for name, *_ in methods],
                  "dynamics_propagation": dict(zip(
                      ("derivative_window", "thrust_derivative_weight", "rotational_derivative_weight",
                       "derivative_jerk_penalty", "thrust_decay_time", "rotational_input_decay_time"),
                      settings)),
                  "files": {str(path.resolve()): hashlib.sha256(path.read_bytes()).hexdigest()
                            for path in (args.replay, args.refined_config, Path(__file__))
                            if path.is_file()}}
    if not args.px4_only:
        data_root = args.output / "data"
        generate_dataset(data_root)
        synthetic_out = args.output / "synthetic"
        synthetic_out.mkdir()
        synthetic_benchmark(data_root, args.splits, methods, args.replay, synthetic_out)
        platforms["synthetic"] = synthetic_out
    if not args.synthetic_only:
        from benchmark_px4_gazebo import evaluate
        px4_out = args.output / "px4"
        px4_out.mkdir()
        evaluate(argparse.Namespace(recordings=args.recordings, output=px4_out, models=args.models,
                                    replay=args.replay, refined_config=args.refined_config,
                                    short_replay=None, seed=args.seed, intent=True), px4_out, settings)
        platforms["px4"] = px4_out
    merge_overview(platforms, args.output)
    (args.output / "provenance.json").write_text(json.dumps(provenance, indent=2) + "\n")


if __name__ == "__main__":
    main()

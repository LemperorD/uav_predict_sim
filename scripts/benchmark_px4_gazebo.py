#!/usr/bin/env python3
"""Score the native predictors on completed Gazebo x500 recordings."""

import argparse
import csv
import hashlib
import json
from pathlib import Path
import struct
import subprocess
import sys

import numpy as np
from scipy.spatial.transform import Rotation, Slerp
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src/predictor/training"))
from uav_training.dataset import COUNT, HISTORY_SECONDS, INPUT_STEP, STEP, load_splits
from uav_training.evaluation import point_metrics
from uav_training.native import replay

POSITION_STD = 0.15
ATTITUDE_STD = 0.05
NOISE_REPEATS = 3
LEVELS = ("nominal", "high")
PROPAGATION_KEYS = ("derivative_window", "thrust_derivative_weight", "rotational_derivative_weight",
                    "derivative_jerk_penalty", "thrust_decay_time", "rotational_input_decay_time")


def refinement_settings(config):
    params = yaml.safe_load(config.read_text())["/**"]["ros__parameters"]
    return [params[f"dynamics_{key}"] for key in PROPAGATION_KEYS]


def resample(path, flight):
    data = np.loadtxt(path, delimiter=",", skiprows=1, ndmin=2)
    if data.shape[1] != 8 or len(data) < 2 or not np.isfinite(data).all():
        raise ValueError(f"Invalid ground truth in {path}")
    time = data[:, 0] - flight["start_s"]
    end = flight["duration_s"]
    gaps = np.diff(time)
    in_maneuver = (time[:-1] < end) & (time[1:] > 0)
    if time[0] > 0 or time[-1] < end or (gaps <= 0).any() or gaps[in_maneuver].max() > 0.06:
        raise ValueError(f"Incomplete or irregular maneuver ground truth in {path}")
    grid = np.arange(int(np.floor(end / INPUT_STEP)) + 1) * INPUT_STEP
    grid = grid[grid <= end]
    position = np.column_stack([np.interp(grid, time, data[:, axis]) for axis in (1, 2, 3)])
    # Gazebo exports WXYZ. SciPy's quaternion representation is XYZW.
    attitude = Slerp(time, Rotation.from_quat(data[:, [5, 6, 7, 4]]))(grid)
    flight["max_truth_gap_s"] = float(gaps[in_maneuver].max())
    flight["resampled_poses"] = len(grid)
    speed = np.linalg.norm(np.gradient(position, INPUT_STEP, axis=0), axis=1)
    flight["speed_rms_mps"] = float(np.sqrt(np.mean(speed**2)))
    flight["speed_max_mps"] = float(speed.max())
    return grid, position, attitude


def create_dataset(recordings, root, seed):
    rng = np.random.default_rng(seed)
    flights = {}
    for path in sorted(recordings.glob("*/flight.json")):
        flight = json.loads(path.read_text())
        flight["id"] = path.parent.name
        truth_file = path.with_name("ground_truth.csv")
        flight["truth_csv_sha256"] = hashlib.sha256(truth_file.read_bytes()).hexdigest()
        time, position, attitude = resample(truth_file, flight)
        rotation = attitude.as_matrix()
        destination = root / flight["level"]
        destination.mkdir(parents=True, exist_ok=True)
        for repeat in range(NOISE_REPEATS):
            name = f"{flight['id']}_n{repeat}"
            noise = Rotation.from_rotvec(rng.normal(0, ATTITUDE_STD, position.shape))
            q = (attitude * noise).as_quat()[:, [3, 0, 1, 2]]
            pose = np.column_stack((position + rng.normal(0, POSITION_STD, position.shape), q))
            np.savez_compressed(destination / f"{name}.npz", t=time, truth=position,
                                rotation=rotation, pose=pose)
            flights[name] = flight
    return flights


def evaluate(args, output, settings):
    flights = create_dataset(args.recordings, output / "data", args.seed)
    levels = [level for level in LEVELS if any(flight["level"] == level for flight in flights.values())]
    if not levels:
        raise ValueError(f"No completed flights under {args.recordings}")
    methods = {name: (name, None, None) for name in ("cv", "ca", "pose_kf", "dynamics")}
    methods["refined"] = ("dynamics", None, settings)
    if args.intent:
        methods["intent_no_trend"] = ("dynamics_intent_no_trend", None, settings)
        methods["intent"] = ("dynamics_intent", None, settings)
    if args.models:
        for method, suffix in (("gpr", ".gp"), ("dynamics_gp", ".gp"), ("refined_gp", ".gp"),
                               ("limm", ".pt"), ("gru", ".pt")):
            model = args.models / (method + suffix)
            if not model.is_file():
                raise FileNotFoundError(model)
            methods[method] = (("dynamics_gp" if method == "refined_gp" else method), model,
                               settings if method == "refined_gp" else None)
    used_files = {name: model for name, (_, model, _) in methods.items() if model is not None}
    used_files.update(replay=args.replay, refined_config=args.refined_config)
    if args.short_replay:
        used_files["short_replay"] = args.short_replay
    provenance = {"noise_seed": args.seed, "noise_repeats_per_flight": NOISE_REPEATS,
                  "position_std_m": POSITION_STD, "attitude_std_rad": ATTITUDE_STD,
                  "input_step_s": INPUT_STEP, "history_s": HISTORY_SECONDS,
                  "forecast_step_s": STEP, "forecast_count": COUNT,
                  "dynamics_propagation": dict(zip(PROPAGATION_KEYS, settings)),
                  "files": {name: {"path": str(path.resolve()),
                                   "sha256": hashlib.sha256(path.read_bytes()).hexdigest()}
                            for name, path in used_files.items()},
                  "flights": {flight["id"]: flight for flight in flights.values()}}
    (output / "provenance.json").write_text(json.dumps(provenance, indent=2) + "\n")

    per_flight = []
    for level, dataset in zip(levels, load_splits(output / "data", levels, include_index=True)):
        history, target, rotation, truth_id, index = dataset
        groups = [np.flatnonzero(truth_id == key) for key in np.unique(truth_id)]
        lead = STEP * np.arange(1, COUNT + 1)
        stage_dir = output / level
        stage_dir.mkdir()
        np.savez_compressed(stage_dir / "reference.npz", **index, truth_position=target,
                            truth_rotation=rotation, forecast_time_s=lead)

        def score(name, prediction):
            if (prediction.shape[:2] != target.shape[:2] or prediction.shape[-1] not in (3, 43)
                    or not np.isfinite(prediction).all()):
                raise ValueError(f"Invalid {name} forecasts for {level}")
            metrics, errors = point_metrics(prediction, target, rotation)
            np.savez_compressed(stage_dir / f"{name}.npz", forecast=prediction, error_m=errors)
            for group in groups:
                flight = flights[index["source"][group[0]]]
                per_flight.append(dict(level=level, family=flight["family"], flight=flight["id"],
                                       windows=len(group), method=name,
                                       **{key: float(values[group].mean()) for key, values in metrics.items()}))
            print(f"{level}/{name}: scored {len(history)} windows", flush=True)

        for name, (method, model, propagation) in methods.items():
            prediction = replay(args.replay, method, history, model, propagation)
            score(name, prediction)
            if name == "refined_gp":
                refined_gp = prediction[..., :3]
        if args.short_replay:
            # Reuse the previous experiment's C++ short-window replay and 0.5–1 s smoothstep.
            payload = struct.pack("=QQ", *history.shape[:2]) + np.ascontiguousarray(history).tobytes()
            response = subprocess.run([str(args.short_replay), *map(str, settings)], input=payload,
                                      stdout=subprocess.PIPE, check=True)
            short = np.frombuffer(response.stdout, dtype=np.float64).reshape(target.shape)
            score("short_omega", short)
            blend = np.clip((lead - 0.5) / 0.5, 0, 1)[None, :, None]
            blend = blend**2 * (3.0 - 2.0 * blend)
            score("two_stage", (1.0 - blend) * short + blend * refined_gp)

    summary = []
    for level in (*levels, "all"):
        for method in dict.fromkeys(row["method"] for row in per_flight):
            rows = [row for row in per_flight if row["method"] == method and level in (row["level"], "all")]
            summary.append(dict(level=level, method=method, flights=len(rows),
                                windows=sum(row["windows"] for row in rows),
                                **{key: float(np.mean([row[key] for row in rows])) for key in rows[0]
                                   if key not in ("level", "family", "flight", "windows", "method")}))
    for filename, rows in (("comparison.csv", summary), ("per_flight.csv", per_flight)):
        fields = list(dict.fromkeys(key for row in rows for key in row))
        with (output / filename).open("w", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=fields)
            writer.writeheader()
            writer.writerows(rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--recordings", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--models", type=Path, help="existing GPR, dynamics GP, refined GP, LIMM and GRU weights")
    parser.add_argument("--replay", type=Path, default=ROOT / "build/predictor/predictor_replay")
    parser.add_argument("--intent", action="store_true", help="include maneuver intent and its no-trend ablation")
    parser.add_argument("--short-replay", type=Path, help="previous experiment's compiled replay_short")
    parser.add_argument("--refined-config", type=Path, default=ROOT / "src/predictor/config/dynamics_refined.yaml")
    parser.add_argument("--seed", type=int, default=1207)
    args = parser.parse_args()
    if args.short_replay and not args.models:
        parser.error("--short-replay requires --models for the fusion's GP branch")
    settings = refinement_settings(args.refined_config)
    args.output.mkdir(parents=True, exist_ok=False)
    evaluate(args, args.output, settings)


if __name__ == "__main__":
    main()

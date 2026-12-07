#!/usr/bin/env python3
"""Compare inferred dynamics inputs with known inputs in the synthetic maneuver suite."""

import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from benchmark_px4_gazebo import ROOT, refinement_settings
from uav_training.dataset import COUNT, HISTORY_SAMPLES, INPUT_STEP, SAMPLE_INTERVAL, STEP, forecast_origins
from uav_training.evaluation import HORIZONS, point_metrics
from uav_training.native import replay
from uav_training.scenarios import FAMILIES, simulate


def flight_windows(seed, family, shifted):
    truth, _ = simulate(seed, family, duration=14., shifted=shifted)
    rng = np.random.default_rng(seed + 100_000)
    position = truth["truth"] + rng.normal(0, .15, truth["truth"].shape)
    attitude_noise = Rotation.from_rotvec(rng.normal(0, .05, position.shape))
    attitude = (Rotation.from_matrix(truth["rotation"]) * attitude_noise).as_quat()
    pose = np.column_stack((position, attitude[:, [3, 0, 1, 2]]))
    origins = np.asarray(forecast_origins(len(pose)))
    history_index = origins[:, None] - np.arange(HISTORY_SAMPLES - 1, -1, -1)
    future_index = origins[:, None] + SAMPLE_INTERVAL * np.arange(1, COUNT + 1)
    alpha = np.gradient(truth["body_rate"], INPUT_STEP, axis=0, edge_order=2)
    inputs = np.column_stack((truth["specific_thrust"], alpha))
    return pose[history_index], truth["truth"][future_index], truth["rotation"][future_index], inputs[future_index]


def score(prediction, positions, rotations, inputs):
    metrics, _ = point_metrics(prediction, positions, rotations)
    squared = np.square(prediction[..., 7:] - inputs)
    candidates = prediction[:, np.asarray(HORIZONS) - 1, 3:7]
    error = Rotation.from_quat(candidates[..., [1, 2, 3, 0]].reshape(-1, 4)).inv() * Rotation.from_matrix(
        rotations[:, np.asarray(HORIZONS) - 1].reshape(-1, 3, 3))
    degrees = np.rad2deg(error.magnitude()).reshape(len(positions), len(HORIZONS))
    for column, horizon in enumerate(HORIZONS):
        label = f"{horizon * STEP:g}s"
        metrics[f"attitude_error_{label}_deg"] = degrees[:, column]
        metrics[f"thrust_mse_{label}"] = squared[:, :horizon, 0].mean(axis=1)
        metrics[f"rotation_input_mse_{label}"] = squared[:, :horizon, 1:].sum(axis=-1).mean(axis=1)
    return metrics


def write_scores(path, rows, key_fields, metric_fields):
    output = []
    for row in rows:
        fields = {key: row[key] for key in key_fields}
        for key in metric_fields:
            if "_mse_" in key:
                fields[key.replace("_mse_", "_rmse_")] = float(np.sqrt(row[key]))
            else:
                fields[key] = row[key]
        output.append(fields)
    with path.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(output[0]))
        writer.writeheader()
        writer.writerows(output)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--replay", type=Path, default=ROOT / "build/predictor/predictor_replay")
    parser.add_argument("--refined-config", type=Path, default=ROOT / "src/predictor/config/dynamics_refined.yaml")
    parser.add_argument("--seed", type=int, default=37001)
    parser.add_argument("--flights-per-family", type=int, default=3)
    args = parser.parse_args()
    if not 0 < args.flights_per_family <= 100 or args.seed < 0:
        parser.error("require 1–100 flights per family and a nonnegative seed")
    settings = refinement_settings(args.refined_config)
    args.output.mkdir(parents=True, exist_ok=False)
    summary, per_flight = [], []
    for split, shift in (("nominal", False), ("shifted", True)):
        flight_ids = [(family, args.seed + 10_000 * shift + index * len(FAMILIES) + column)
                      for index in range(args.flights_per_family) for column, family in enumerate(FAMILIES)]
        flights = [flight_windows(seed, family, shift) for family, seed in flight_ids]
        histories, positions, rotations, inputs = (np.concatenate(parts) for parts in zip(*flights))
        groups = np.split(np.arange(len(histories)), np.cumsum([len(flight[0]) for flight in flights[:-1]]))
        for name, method, propagation in (("dynamics", "dynamics", None), ("refined", "dynamics", settings),
                                           ("intent_no_trend", "dynamics_intent_no_trend", settings),
                                           ("intent", "dynamics_intent", settings)):
            forecast = replay(args.replay, method, histories, dynamics_propagation=propagation, dynamics_state=True)
            if forecast.shape != (*positions.shape[:2], 11) or not np.isfinite(forecast).all():
                raise ValueError(f"Invalid state forecast for {split}/{name}")
            metrics = score(forecast, positions, rotations, inputs)
            rows = [{key: float(value[group].mean()) for key, value in metrics.items()} for group in groups]
            per_flight.extend(dict(split=split, family=family, seed=seed, method=name, windows=len(group), **row)
                              for (family, seed), group, row in zip(flight_ids, groups, rows))
            summary.append(dict(split=split, method=name, flights=len(rows), windows=len(histories),
                                **{key: float(np.mean([row[key] for row in rows])) for key in metrics}))
            print(f"{split}/{name}: {len(rows)} flights, {len(histories)} windows", flush=True)
    write_scores(args.output / "comparison.csv", summary, ("split", "method", "flights", "windows"), metrics)
    write_scores(args.output / "per_flight.csv", per_flight, ("split", "family", "seed", "method", "windows"), metrics)
    files = {str(path.resolve()): hashlib.sha256(path.read_bytes()).hexdigest()
             for path in (args.replay, args.refined_config, Path(__file__))}
    (args.output / "provenance.json").write_text(json.dumps({"seed": args.seed,
        "flights_per_family_per_split": args.flights_per_family, "position_noise_std_m": .15,
        "attitude_noise_std_rad": .05, "rotation_input_truth": "time derivative of body angular rate",
        "files_sha256": files}, indent=2) + "\n")


if __name__ == "__main__":
    main()

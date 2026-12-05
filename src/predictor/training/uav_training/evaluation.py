"""Evaluate native forecasts on matched origins and preserve per-flight results."""
import csv
import hashlib
import json
from pathlib import Path

import numpy as np

from .dataset import COUNT, STEP, load_splits
from .geometry import log, matrix
from .native import replay

HORIZONS = (5, 10, 20)
CHI_SQUARED_90_DF6 = 10.6446406756684
PAIRS = (
    ("dynamics_gp", "dynamics"),
    ("dynamics_gp", "pose_kf"),
    ("dynamics_gp", "gpr"),
)


def point_metrics(prediction, target, rotations):
    error = np.linalg.norm(prediction[..., :3] - target, axis=-1)
    metrics = {}
    for index in HORIZONS:
        label = f"{index * STEP:g}s"
        metrics[f"ade_{label}_m"] = error[:, :index].mean(axis=1)
        metrics[f"fde_{label}_m"] = error[:, index - 1]
    if prediction.shape[-1] == 43:
        # The calibration metrics only need the three reported horizons.
        forecast = prediction[:, np.asarray(HORIZONS) - 1]
        actual = rotations[:, np.asarray(HORIZONS) - 1]
        rotation_error = np.stack([
            log(matrix(quaternion).T @ rotation)
            for quaternion, rotation in zip(forecast[..., 3:7].reshape(-1, 4),
                                            actual.reshape(-1, 3, 3))
        ]).reshape(len(error), len(HORIZONS), 3)
        translation_error = target[:, np.asarray(HORIZONS) - 1] - forecast[..., :3]
        residual = np.concatenate((translation_error, rotation_error), axis=-1)
        covariance = forecast[..., 7:].reshape(len(error), len(HORIZONS), 6, 6)
        factor = np.linalg.cholesky(covariance)
        white = np.linalg.solve(factor, residual[..., None])[..., 0]
        squared_distance = np.square(white).sum(-1)
        logdet = 2 * np.log(np.diagonal(factor, axis1=-2, axis2=-1)).sum(-1)
        for column, index in enumerate(HORIZONS):
            label = f"{index * STEP:g}s"
            metrics[f"attitude_error_{label}_rad"] = np.linalg.norm(rotation_error[:, column], axis=-1)
            metrics[f"coverage_90_{label}"] = squared_distance[:, column] <= CHI_SQUARED_90_DF6
            metrics[f"pose_nll_{label}"] = .5 * (
                squared_distance[:, column] + logdet[:, column] + 6 * np.log(2 * np.pi))
            translation_variance = np.diagonal(covariance[:, column, :3, :3], axis1=-2, axis2=-1)
            metrics[f"position_std_rms_{label}_m"] = np.sqrt(translation_variance.mean(axis=1))
    return metrics, error


def paired_intervals(scores, rng):
    intervals = {}
    for method, baseline in PAIRS:
        if method not in scores or baseline not in scores:
            continue
        left, right = scores[method], scores[baseline]
        indices = rng.integers(len(left), size=(4000, len(left)))
        metrics = {}
        for index in HORIZONS:
            metric = f"fde_{index * STEP:g}s_m"
            difference = np.asarray([a[metric] - b[metric] for a, b in zip(left, right)])
            interval = np.quantile(difference[indices].mean(axis=1), [.025, .975])
            metrics[metric] = {"difference_m": float(difference.mean()),
                               "ci95_m": interval.tolist(),
                               "improved_flights": int(np.count_nonzero(difference < 0))}
        intervals[f"{method}_minus_{baseline}"] = metrics
    return intervals


def evaluate(args, model_suffixes):
    meta_path = Path(args.data) / "manifest.json"
    flight_metadata = json.loads(meta_path.read_text())["flights"] if meta_path.is_file() else {}
    if args.artifacts is not None:
        args.artifacts.mkdir(parents=True, exist_ok=False)
        files = [args.replay, *[
            args.models / (method + model_suffixes[method])
            for method in args.methods if method in model_suffixes
        ]]
        if meta_path.is_file():
            files.append(meta_path)
        provenance = {
            "sha256": {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in files},
            "splits": args.splits, "methods": args.methods,
            "bootstrap_seed": 2718, "bootstrap_resamples": 4000,
        }
        (args.artifacts / "provenance.json").write_text(json.dumps(provenance, indent=2) + "\n")
    results, details = {}, {}
    rng = np.random.default_rng(2718)
    for split, dataset in zip(args.splits, load_splits(args.data, args.splits, include_index=True)):
        history, target, rotations, flight, index = dataset
        ids, inverse = np.unique(flight, return_inverse=True)
        groups = [inverse == i for i in range(len(ids))]
        metadata = []
        for mid, group in zip(ids, groups):
            recording = index["source"][np.flatnonzero(group)[0]]
            entry = flight_metadata.get(recording, {})
            metadata.append({"flight_id": entry.get("trajectory_id", mid.item()),
                             "family": entry.get("family", "unknown"),
                             "truth_sha256": mid.item(), "windows": int(group.sum())})
        scores, curves, family_scores, summary = {}, {}, {}, {}
        families = sorted({entry["family"] for entry in metadata})
        if args.artifacts is not None:
            split_dir = args.artifacts / split
            split_dir.mkdir()
            np.savez_compressed(split_dir / "reference.npz", **index, truth_position=target,
                                truth_rotation=rotations, truth_flight=flight,
                                forecast_time_s=np.arange(1, COUNT + 1) * STEP)

        for method in args.methods:
            model = args.models / (method + model_suffixes[method]) if method in model_suffixes else None
            prediction = replay(args.replay, method, history, model)
            expected = 43 if method in ("gpr", "dynamics_gp") else 3
            if prediction.shape != (len(history), COUNT, expected) or not np.isfinite(prediction).all():
                raise ValueError(f"Invalid {method} forecast shape or nonfinite values in {split}")
            pointwise, errors = point_metrics(prediction, target, rotations)
            flights = [{key: float(value[group].mean()) for key, value in pointwise.items()}
                       for group in groups]
            scores[method] = flights
            summary[method] = {key: float(np.mean([row[key] for row in flights]))
                               for key in pointwise}
            curves[method] = np.stack([errors[group].mean(axis=0) for group in groups]).mean(axis=0).tolist()
            family_scores[method] = {}
            for family in families:
                rows = [row for row, entry in zip(flights, metadata) if entry["family"] == family]
                family_scores[method][family] = {
                    key: float(np.mean([row[key] for row in rows])) for key in pointwise
                }
            if args.artifacts is not None:
                parts = {"position": prediction[..., :3]}
                if expected == 43:
                    parts.update(quaternion_wxyz=prediction[..., 3:7],
                                 pose_covariance=prediction[..., 7:].reshape(len(history), COUNT, 6, 6))
                np.savez_compressed(split_dir / f"{method}.npz", **parts)

        results[split] = summary
        details[split] = {"flight_count": len(ids), "window_count": len(history),
                          "flights": metadata, "per_flight": scores, "per_family": family_scores,
                          "mean_displacement_by_step_m": curves,
                          "paired_flight_bootstrap": paired_intervals(scores, rng)}
    if args.artifacts is not None:
        (args.artifacts / "metrics.json").write_text(json.dumps(results, indent=2, allow_nan=False) + "\n")
        (args.artifacts / "details.json").write_text(json.dumps(details, indent=2, allow_nan=False) + "\n")
        rows = [dict(split=split, method=method, **metrics)
                for split, methods in results.items() for method, metrics in methods.items()]
        fields = list(dict.fromkeys(key for row in rows for key in row))
        with (args.artifacts / "comparison.csv").open("w", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=fields)
            writer.writeheader()
            writer.writerows(rows)
    return results

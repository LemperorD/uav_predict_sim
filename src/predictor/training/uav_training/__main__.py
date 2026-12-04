"""Generate simulation data, train models, or benchmark native predictions."""
import argparse
import json
from pathlib import Path

import numpy as np

from .dataset import load_splits
from .geometry import log, matrix
from .native import replay

METHODS = ("cv", "ca", "pose_kf", "dynamics", "limm", "gru", "gpr", "dynamics_gp")
MODELS = {"limm": ".pt", "gru": ".pt", "gpr": ".gp", "dynamics_gp": ".gp"}


def benchmark(args):
    results = {}
    for split, dataset in zip(("test", "ood"), load_splits(args.data, ("test", "ood"))):
        history, target, rotations, flight = dataset
        groups = [flight == group for group in np.unique(flight)]

        def macro(values):
            return float(np.mean([values[group].mean() for group in groups]))

        scores = {}
        for method in args.methods:
            model = args.models / (method + MODELS[method]) if method in MODELS else None
            prediction = replay(args.replay, method, history, model)
            if not np.isfinite(prediction).all():
                raise ValueError(f"Nonfinite {method} forecasts")
            errors = np.linalg.norm(prediction[..., :3] - target, axis=-1)
            metrics = {}
            for horizon in (5, 10, 20):
                metrics[f"ade_{horizon / 10:g}s_m"] = macro(errors[:, :horizon])
                metrics[f"fde_{horizon / 10:g}s_m"] = macro(errors[:, horizon - 1])
            if prediction.shape[-1] == 43:
                orientation = prediction[..., 3:7].reshape(-1, 4)
                rotation_error = np.stack([log(matrix(q).T @ r)
                                           for q, r in zip(orientation, rotations.reshape(-1, 3, 3))])
                rotation_error = rotation_error.reshape(*errors.shape, 3)
                residual = np.concatenate((target - prediction[..., :3], rotation_error), axis=-1)
                covariance = prediction[..., 7:].reshape(*errors.shape, 6, 6)
                squared_distance = (residual * np.linalg.solve(covariance, residual[..., None])[..., 0]).sum(-1)
                for horizon in (5, 10, 20):
                    metrics[f"attitude_error_{horizon / 10:g}s_rad"] = macro(
                        np.linalg.norm(rotation_error[:, horizon - 1], axis=-1))
                    metrics[f"coverage_90_{horizon / 10:g}s"] = macro(
                        squared_distance[:, horizon - 1] <= 10.6446406756684)
            scores[method] = metrics
        results[split] = scores
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    generate = commands.add_parser("generate")
    generate.add_argument("--data", type=Path, required=True)
    generate.add_argument("--seed", type=int, default=42)
    generate.add_argument("--flights-per-split", type=int)
    train = commands.add_parser("train")
    train.add_argument("method", choices=MODELS)
    train.add_argument("--data", type=Path, required=True)
    train.add_argument("--output", type=Path, required=True)
    train.add_argument("--epochs", type=int, default=40)
    train.add_argument("--seed", type=int, default=42)
    train.add_argument("--max-samples", type=int, default=768)
    measure = commands.add_parser("benchmark")
    measure.add_argument("--data", type=Path, required=True)
    measure.add_argument("--models", type=Path, default=Path("outputs/models"))
    measure.add_argument("--methods", nargs="+", choices=METHODS, default=METHODS)
    for command in (train, measure):
        command.add_argument("--replay", type=Path, default=Path("build/predictor/predictor_replay"))
    args = parser.parse_args()
    if args.command == "generate":
        from .scenarios import generate
        count = args.flights_per_split
        splits = dict.fromkeys(("train", "val", "test", "ood"), count) if count is not None else None
        generate(args.data, counts=splits, seed=args.seed)
    elif args.command == "train":
        if args.epochs < 1 or not 2 <= args.max_samples <= 2048:
            parser.error("Require at least one epoch and 2–2048 GP samples")
        if args.output.exists():
            parser.error(f"Output already exists: {args.output}")
        train_set, validation_set = load_splits(args.data, ("train", "val"))
        args.output.parent.mkdir(parents=True, exist_ok=True)
        if args.method in ("limm", "gru"):
            from .neural import fit
            score = fit(args.method, train_set, validation_set, args.output, args.epochs, args.seed)
            print(json.dumps({"validation_loss": score}))
        else:
            from .gaussian import fit
            score = fit(args.method, train_set, args.replay, args.output, args.max_samples, args.seed)
            print(json.dumps({"training_negative_log_likelihood_without_constants": score}))
    else:
        print(json.dumps(benchmark(args), indent=2))


if __name__ == "__main__":
    main()

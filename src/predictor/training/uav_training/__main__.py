"""Generate simulation data, train models, or benchmark native predictions."""
import argparse
import json
from pathlib import Path

from .dataset import load_splits

METHODS = ("cv", "ca", "pose_kf", "dynamics", "limm", "gru", "gpr", "dynamics_gp")
MODELS = {"limm": ".pt", "gru": ".pt", "gpr": ".gp", "dynamics_gp": ".gp"}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    generate = commands.add_parser("generate")
    generate.add_argument("--data", type=Path, required=True)
    generate.add_argument("--seed", type=int, default=42)
    generate.add_argument("--flights-per-split", type=int)
    generate.add_argument("--generalization", action="store_true",
                          help="hold out two maneuver families and record a sensor-noise shift")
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
    measure.add_argument("--splits", nargs="+", choices=("test", "ood", "unseen", "noise"),
                         default=("test", "ood"))
    measure.add_argument("--artifacts", type=Path, help="new directory for metrics and native forecasts")
    for command in (train, measure):
        command.add_argument("--replay", type=Path, default=Path("build/predictor/predictor_replay"))
    args = parser.parse_args()
    if args.command == "generate":
        from .scenarios import GENERALIZATION_COUNTS, generate
        count = args.flights_per_split
        names = GENERALIZATION_COUNTS if args.generalization else ("train", "val", "test", "ood")
        splits = dict.fromkeys(names, count) if count is not None else None
        generate(args.data, counts=splits, seed=args.seed, generalization=args.generalization)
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
        from .evaluation import evaluate
        print(json.dumps(evaluate(args, MODELS), indent=2, allow_nan=False))


if __name__ == "__main__":
    main()

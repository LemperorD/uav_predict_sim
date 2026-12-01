"""Train and evaluate causal neural derivatives against polynomial/EKF baselines."""
import argparse
import copy
from dataclasses import asdict
import hashlib
import json
from pathlib import Path
import random
import time

import numpy as np
import torch
from torch.utils.data import DataLoader

from uav_dynamics import Config as EKFConfig, DynamicsEstimator
from uav_dynamics.geometry import exp, log, matrix, quaternion
from .data import Windows, generate, load_flight, validate_manifest
from .model import (
    Config,
    NeuralDifferentiator,
    SCALES,
    decode_estimate,
    encode_window,
    load_model,
    save_model,
)


BLOCKS = {
    "velocity": slice(6, 9),
    "acceleration": slice(9, 12),
    "omega": slice(12, 15),
    "alpha": slice(15, 18),
}
TRUTH = {"velocity": "v", "acceleration": "a", "omega": "w", "alpha": "alpha"}


def seed_all(seed):
    random.seed(seed)
    np.random.seed(seed)
    torch.manual_seed(seed)
    torch.set_num_threads(1)
    torch.use_deterministic_algorithms(True)


def train(config, training, validation, seed, epochs, output):
    seed_all(seed)
    model = NeuralDifferentiator(config)
    optimizer = torch.optim.AdamW(model.parameters(), lr=0.002, weight_decay=0.001)
    loader = DataLoader(
        training,
        batch_size=128,
        shuffle=True,
        generator=torch.Generator().manual_seed(seed),
    )
    valid = DataLoader(validation, batch_size=256)
    best = float("inf")
    best_epoch = 0
    best_state = None
    history = []
    begin = time.perf_counter()
    for epoch in range(epochs):
        model.train()
        total = 0.0
        for features, base, truth in loader:
            optimizer.zero_grad(set_to_none=True)
            loss = model.loss(features, base, truth)
            if not torch.isfinite(loss):
                raise FloatingPointError("Nonfinite derivative training loss")
            loss.backward()
            torch.nn.utils.clip_grad_norm_(
                model.parameters(), 5.0, error_if_nonfinite=True
            )
            optimizer.step()
            total += loss.item() * len(features)
        model.eval()
        score = 0.0
        with torch.inference_mode():
            for f, b, y in valid:
                score += model.loss(f, b, y).item() * len(f)
        score /= len(validation)
        history.append(
            {"epoch": epoch + 1, "train_loss": total / len(training), "val_loss": score}
        )
        if score < best:
            best = score
            best_epoch = epoch + 1
            best_state = copy.deepcopy(model.state_dict())
        if epoch == 0 or (epoch + 1) % 10 == 0:
            print(
                f"{config.kind} seed={seed} epoch={epoch+1} val={score:.5f}", flush=True
            )
        if epoch + 1 - best_epoch >= 10:
            break
    model.load_state_dict(best_state)
    model.eval()
    metadata = {
        "seed": seed,
        "history": history,
        "best_epoch": best_epoch,
        "best_val_loss": best,
        "parameters": sum(p.numel() for p in model.parameters()),
        "training_seconds": time.perf_counter() - begin,
        "training_sha256": training.hashes,
        "validation_sha256": validation.hashes,
    }
    save_model(output, model, metadata)
    return model, metadata


def fit_linear(training, validation):
    # Supervised linear control: helps distinguish neural architecture from
    # simply learning a smoother polynomial shrinkage under the same labels.
    def x(d):
        return np.column_stack(
            (
                d.features.numpy().reshape(len(d), -1),
                d.baseline.numpy() / SCALES,
                np.ones(len(d)),
            )
        )

    a = x(training)
    b = training.labels.numpy() / SCALES
    v = x(validation)
    truth = validation.labels.numpy() / SCALES
    gram = a.T @ a
    rhs = a.T @ b
    candidates = []
    for ridge in [0.01, 0.1, 1.0, 10.0]:
        regularizer = np.eye(gram.shape[0]) * ridge
        regularizer[-1, -1] = 0
        weights = np.linalg.solve(gram + regularizer, rhs)
        loss = float(np.mean((v @ weights - truth) ** 2))
        candidates.append((loss, ridge, weights))
    loss, ridge, weights = min(candidates, key=lambda r: r[0])
    return weights, {
        "ridge": ridge,
        "validation_loss": loss,
        "candidates": [{"ridge": r, "validation_loss": l} for l, r, _ in candidates],
    }


def select_polynomial(folder, config):
    """Select an endpoint polynomial window/degree on validation only."""
    candidates = []
    for history in [31, 51, 81, 101]:
        for degree in [2, 3]:
            c = Config(
                history=history,
                degree=degree,
                hidden=config.hidden,
                layers=config.layers,
            )
            d = Windows(folder, c, stride=10)
            # All candidates use identical grid origins after 3 s.
            mask = np.array([i * c.dt >= 3.0 - 1e-8 for _, i in d.records])
            loss = float(
                np.mean(
                    ((d.baseline.numpy()[mask] - d.labels.numpy()[mask]) / SCALES) ** 2
                )
            )
            candidates.append(
                {"history": history, "degree": degree, "validation_loss": loss}
            )
    best = min(candidates, key=lambda x: x["validation_loss"])
    return (
        Config(
            history=best["history"],
            degree=best["degree"],
            hidden=config.hidden,
            layers=config.layers,
        ),
        {"selected": best, "candidates": candidates},
    )


def polynomial_values(dataset, folder, config):
    values = []
    flights = {name: load_flight(folder / name) for name in dataset.hashes}
    for name, index in dataset.records:
        if index < config.history - 1:
            values.append(np.zeros(18))
            continue
        _, base = encode_window(
            flights[name]["poses"][index - config.history + 1 : index + 1], config
        )
        values.append(base)
    return np.array(values)


def raw_values(window, dt):
    p = window[:, :3]
    r = [matrix(q) for q in window[-3:, 3:]]
    w = log(r[-2].T @ r[-1]) / dt
    old = log(r[-3].T @ r[-2]) / dt
    return np.r_[
        np.zeros(6),
        (p[-1] - p[-2]) / dt,
        (p[-1] - 2 * p[-2] + p[-3]) / dt ** 2,
        w,
        (w - old) / dt,
    ]


def ekf_values(flight, config):
    e = DynamicsEstimator(EKFConfig(gravity=config.gravity))
    output = {}
    for i, (t, pose) in enumerate(zip(flight["t"], flight["poses"])):
        e.update(t, pose[:3], pose[3:])
        if not e.ready:
            continue
        s = e.estimate()
        r = matrix(pose[3:])
        er = matrix(s["quaternion"])
        a = s["specific_thrust"] * er[:, 2] - [0, 0, config.gravity]
        output[i] = np.r_[
            s["position"] - pose[:3],
            log(r.T @ er),
            s["velocity"],
            a,
            s["omega"],
            s["angular_acceleration"],
        ]
    return output


def predictions(model, dataset):
    values = []
    begin = time.perf_counter()
    with torch.inference_mode():
        for f, b, _ in DataLoader(dataset, batch_size=256):
            values.append(model(f, b).numpy())
    return np.concatenate(values), 1000 * (time.perf_counter() - begin) / len(dataset)


def score(values, dataset, folder, config):
    per_flight = {}
    timings = []
    for name in dataset.hashes:
        rows = np.array([i for i, (f, _) in enumerate(dataset.records) if f == name])
        flight = load_flight(folder / name)
        ix = np.array([dataset.records[i][1] for i in rows])
        keep = flight["t"][ix] >= 3.0 - 1e-8
        rows, ix = rows[keep], ix[keep]
        if not len(rows):
            continue
        y = values[rows]
        result = {}
        for key, sl in BLOCKS.items():
            truth = flight[TRUTH[key]][ix]
            err = y[:, sl] - truth
            result[key + "_RMSE"] = float(np.sqrt(np.mean(np.sum(err ** 2, axis=1))))
            result[key + "_error_increment_RMS"] = float(
                np.sqrt(np.mean(np.sum(np.diff(err, axis=0) ** 2, axis=1)))
            )
            dynamic = float(np.mean(np.var(truth, axis=0))) > 1e-6
            result[key + "_amplitude_ratio"] = (
                float(
                    np.sqrt(
                        np.sum(np.var(y[:, sl], axis=0)) / np.sum(np.var(truth, axis=0))
                    )
                )
                if dynamic
                else None
            )
            if dynamic:
                lags = np.arange(0, 1.001, 0.02)
                losses = []
                for lag in lags:
                    ref = np.column_stack(
                        [
                            np.interp(
                                flight["t"][ix] - lag,
                                flight["t"],
                                flight[TRUTH[key]][:, k],
                            )
                            for k in range(3)
                        ]
                    )
                    losses.append(float(np.mean(np.sum((y[:, sl] - ref) ** 2, axis=1))))
                result[key + "_lag_seconds"] = float(lags[int(np.argmin(losses))])
            else:
                result[key + "_lag_seconds"] = None
        c_est = []
        c_true = []
        mu_est = []
        mu_true = []
        for row, index in zip(y, ix):
            s = decode_estimate(
                flight["poses"][index - config.history + 1 : index + 1],
                row,
                config.gravity,
            )
            c_est.append(s["specific_thrust"])
            c_true.append(np.linalg.norm(flight["a"][index] + [0, 0, config.gravity]))
            j = np.array([1.0, 1.15, 1.8])
            mu_est.append(
                s["angular_acceleration"] + np.cross(s["omega"], j * s["omega"]) / j
            )
            w = flight["w"][index]
            mu_true.append(flight["alpha"][index] + np.cross(w, j * w) / j)
        result["specific_thrust_RMSE"] = float(
            np.sqrt(np.mean((np.array(c_est) - c_true) ** 2))
        )
        result["conditional_mu_RMSE"] = float(
            np.sqrt(np.mean(np.sum((np.array(mu_est) - mu_true) ** 2, axis=1)))
        )
        # Shared smoothed p/R isolates the derivative front-end contribution.
        fde_ca = []
        fde_dynamics = []
        rotation_fde = []
        for rowidx, index, row in zip(rows, ix, y):
            if index % 10 or index + 50 >= len(flight["t"]):
                continue
            window = flight["poses"][index - config.history + 1 : index + 1]
            common = decode_estimate(
                window, dataset.baseline[rowidx].numpy(), config.gravity
            )
            p = common["position"].copy()
            r = matrix(common["quaternion"])
            v = row[6:9].copy()
            w = row[12:15].copy()
            alpha = row[15:18]
            c = float(
                np.clip(
                    np.dot(row[9:12] + [0, 0, config.gravity], r[:, 2]),
                    0,
                    3 * config.gravity,
                )
            )
            truth = flight["p"][index + 50]
            fde_ca.append(float(np.linalg.norm(p + v + 0.5 * row[9:12] - truth)))
            for _ in range(50):
                dt = 0.02
                mid = r @ exp(0.5 * dt * w + 0.125 * dt * dt * alpha)
                a = c * mid[:, 2] - [0, 0, config.gravity]
                p += dt * v + 0.5 * dt * dt * a
                v += dt * a
                r = r @ exp(dt * (w + 0.5 * dt * alpha))
                w += dt * alpha
            fde_dynamics.append(float(np.linalg.norm(p - truth)))
            rotation_fde.append(
                float(np.linalg.norm(log(r.T @ matrix(flight["q"][index + 50]))))
            )
        result["CA_FDE_1s"] = float(np.mean(fde_ca))
        result["dynamics_FDE_1s"] = float(np.mean(fde_dynamics))
        result["rotation_FDE_1s_rad"] = float(np.mean(rotation_fde))
        result["scored_samples"] = len(ix)
        result["forecast_origins"] = len(fde_ca)
        per_flight[name] = result
    keys = [
        k
        for k in next(iter(per_flight.values()))
        if k not in ("scored_samples", "forecast_origins")
    ]
    metrics = {
        k: float(np.mean([r[k] for r in per_flight.values() if r[k] is not None]))
        if any(r[k] is not None for r in per_flight.values())
        else None
        for k in keys
    }
    return {"metrics": metrics, "per_flight": per_flight}


def run(args):
    if args.output.exists():
        raise FileExistsError(args.output)
    args.output.mkdir(parents=True)
    seed_all(0)
    config = Config(hidden=args.hidden, layers=args.layers)
    manifest = validate_manifest(args.data)
    if not np.isclose(manifest["dt"], config.dt):
        raise ValueError("Manifest dt differs from model")
    print("Preparing causal windows", flush=True)
    training = Windows(args.data / "train", config, stride=5)
    validation = Windows(args.data / "val", config, stride=5)
    weights, linear_meta = fit_linear(training, validation)
    polynomial_config, polynomial_meta = select_polynomial(args.data / "val", config)
    np.savez(args.output / "linear.npz", weights=weights)
    models = []
    training_meta = {}
    for kind in args.models:
        for seed in args.seeds:
            c = Config(hidden=args.hidden, layers=args.layers, kind=kind)
            name = f"{kind.upper()}_{seed}"
            if args.reuse_checkpoints:
                original = args.reuse_checkpoints / (name + ".pt")
                model, payload = load_model(original)
                meta = payload["metadata"]
                if (
                    model.config != c
                    or meta["training_sha256"] != training.hashes
                    or meta["validation_sha256"] != validation.hashes
                ):
                    raise ValueError(
                        "Checkpoint config/training/validation sources differ"
                    )
                save_model(args.output / (name + ".pt"), model, meta)
            else:
                model, meta = train(
                    c,
                    training,
                    validation,
                    seed,
                    args.epochs,
                    args.output / (name + ".pt"),
                )
            models.append((name, model))
            training_meta[name] = meta
    result = {
        "protocol": {
            "config": asdict(config),
            "seeds": args.seeds,
            "maximum_epochs": args.epochs,
            "train_stride": 5,
            "evaluation_stride": 1,
            "minimum_scored_t": 3.0,
            "loss": "fixed-scale endpoint-state MSE",
            "splits": "independent random flight parameters before windowing",
            "truth_rotation_derivative_h": 0.001,
            "linear": linear_meta,
            "polynomial_validation": polynomial_meta,
            "torch_version": str(torch.__version__),
            "numpy_version": np.__version__,
        },
        "data_manifest": manifest,
        "training": training_meta,
        "evaluation": {},
    }
    for split in ["test", "ood"]:
        print(f"Evaluating {split}", flush=True)
        dataset = Windows(args.data / split, config, stride=1)
        by_name = {}
        by_name["Polynomial"] = dataset.baseline.numpy()
        by_name["PolynomialValidated"] = polynomial_values(
            dataset, args.data / split, polynomial_config
        )
        raw = []
        ekf = []
        ekf_lookup = {
            name: ekf_values(load_flight(args.data / split / name), config)
            for name in dataset.hashes
        }
        flights = {
            name: load_flight(args.data / split / name) for name in dataset.hashes
        }
        for name, index in dataset.records:
            flight = flights[name]
            window = flight["poses"][index - config.history + 1 : index + 1]
            raw.append(raw_values(window, config.dt))
            ekf.append(ekf_lookup[name].get(index, np.zeros(18)))
        by_name["RawDifference"] = np.array(raw)
        by_name["EKF"] = np.array(ekf)
        x = np.column_stack(
            (
                dataset.features.numpy().reshape(len(dataset), -1),
                dataset.baseline.numpy() / SCALES,
                np.ones(len(dataset)),
            )
        )
        by_name["LinearRidge"] = (x @ weights) * SCALES
        result["evaluation"][split] = {}
        for name, model in models:
            by_name[name], cost = predictions(model, dataset)
            result["evaluation"][split][name] = {"batch_inference_ms_per_window": cost}
        for name, values in by_name.items():
            print(f"Scoring {split}/{name}", flush=True)
            result["evaluation"][split].setdefault(name, {})
            result["evaluation"][split][name].update(
                score(values, dataset, args.data / split, config)
            )
            # Per-window values allow exact derivative trace plots/reanalysis.
            np.savez_compressed(
                args.output / f"{split}_{name}.npz",
                values=values,
                records=np.array(dataset.records, dtype=str),
            )
    summary = {}
    for split, methods in result["evaluation"].items():
        summary[split] = {}
        for group in [
            "RawDifference",
            "Polynomial",
            "PolynomialValidated",
            "EKF",
            "LinearRidge",
        ] + [k.upper() for k in args.models]:
            rows = [
                r["metrics"]
                for n, r in methods.items()
                if n == group or n.startswith(group + "_")
            ]
            summary[split][group] = {
                k: {
                    "mean": float(np.mean([r[k] for r in rows if r[k] is not None])),
                    "seed_sd": float(
                        np.std([r[k] for r in rows if r[k] is not None], ddof=1)
                    )
                    if len(rows) > 1
                    else 0.0,
                }
                for k in rows[0]
                if rows[0][k] is not None
            }
    result["summary"] = summary
    result["source_sha256"] = {
        str(p.relative_to(Path(__file__).parents[2])): hashlib.sha256(
            p.read_bytes()
        ).hexdigest()
        for p in Path(__file__).parent.glob("*.py")
    }
    result["checkpoint_sha256"] = {
        p.name: hashlib.sha256(p.read_bytes()).hexdigest()
        for p in args.output.glob("*.pt")
    }
    (args.output / "results.json").write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n"
    )
    compact = {
        split: {
            name: {
                k: round(row[k]["mean"], 5)
                for k in ("acceleration_RMSE", "alpha_RMSE", "dynamics_FDE_1s")
            }
            for name, row in methods.items()
        }
        for split, methods in summary.items()
    }
    print(json.dumps(compact, indent=2), flush=True)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("command", choices=["generate", "run"])
    p.add_argument("--data", type=Path, required=True)
    p.add_argument("--output", type=Path)
    p.add_argument(
        "--reuse-checkpoints",
        type=Path,
        help="Reuse weights only if config and train/validation hashes match",
    )
    p.add_argument("--epochs", type=int, default=60)
    p.add_argument("--seeds", type=int, nargs="+", default=[11, 22, 33])
    p.add_argument(
        "--models",
        nargs="+",
        choices=["lstm", "transformer"],
        default=["lstm", "transformer"],
    )
    p.add_argument("--hidden", type=int, default=32)
    p.add_argument("--layers", type=int, default=1)
    p.add_argument("--duration", type=float, default=20.0)
    p.add_argument("--counts", type=int, nargs=4, default=[32, 8, 8, 8])
    args = p.parse_args()
    if args.command == "generate":
        if not np.isfinite(args.duration) or args.duration < 6 or min(args.counts) < 1:
            p.error("Require duration>=6 and positive split counts")
        generate(args.data, counts=args.counts, duration=args.duration)
    else:
        if args.output is None or args.epochs < 1:
            p.error("Require --output and positive epochs")
        run(args)


if __name__ == "__main__":
    main()

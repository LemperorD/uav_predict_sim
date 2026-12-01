#!/usr/bin/env python3
"""Scientific plots for causal derivative accuracy, jitter, lag and prediction."""
import argparse
import json
from pathlib import Path

import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt


METHODS = [
    "Polynomial",
    "PolynomialValidated",
    "EKF",
    "LinearRidge",
    "LSTM",
    "TRANSFORMER",
]
LABELS = ["cubic 1.0 s", "validated poly", "EKF", "linear ridge", "LSTM", "Transformer"]
COLORS = ["#94a3b8", "#ca8a04", "#16a34a", "#a855f7", "#ea580c", "#0284c7"]


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--run", type=Path, required=True)
    p.add_argument("--data", type=Path, required=True)
    p.add_argument("--output", type=Path, required=True)
    args = p.parse_args()
    r = json.loads((args.run / "results.json").read_text())
    plt.rcParams.update(
        {"font.size": 10, "axes.spines.top": False, "axes.spines.right": False}
    )
    fig, axs = plt.subplots(2, 3, figsize=(16, 9), constrained_layout=True)
    items = [
        ("velocity_RMSE", "Velocity RMSE", "m/s"),
        ("acceleration_RMSE", "Acceleration RMSE", "m/s²"),
        ("alpha_RMSE", "Angular acceleration RMSE", "rad/s²"),
        (
            "alpha_error_increment_RMS",
            "Angular-acceleration error increments",
            "rad/s²",
        ),
        ("alpha_lag_seconds", "Best nonnegative reference delay", "s"),
        ("dynamics_FDE_1s", "1 s dynamics endpoint distance", "m"),
    ]
    methods = [m for m in METHODS if m in r["summary"]["test"]]
    labels = [LABELS[METHODS.index(m)] for m in methods]
    x = np.arange(len(methods))
    for ax, (key, title, unit) in zip(axs.flat, items):
        for j, split in enumerate(["test", "ood"]):
            means = [r["summary"][split][m][key]["mean"] for m in methods]
            sd = [r["summary"][split][m][key]["seed_sd"] for m in methods]
            ax.bar(
                x + (j - 0.5) * 0.35,
                means,
                0.33,
                yerr=sd,
                capsize=2,
                label="ID" if split == "test" else "higher frequency",
                color="#0284c7" if j == 0 else "#f97316",
            )
        ax.set_xticks(x, labels, rotation=30, ha="right")
        ax.set_title(title)
        ax.set_ylabel(unit)
        ax.grid(axis="y", alpha=0.2)
        if key in ("velocity_RMSE", "acceleration_RMSE", "alpha_RMSE"):
            ax.set_yscale("log")
    axs[0, 0].legend(fontsize=8)
    fig.suptitle(
        "Causal pose differentiation | independent flight splits | error bars: neural training-seed SD",
        fontsize=15,
    )
    args.output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(args.output, dpi=160)
    plt.close(fig)
    # Fixed first mixed flight and first training seed, rather than best test run.
    files = sorted((args.data / "ood").glob("*.npz"))
    name = next((p.name for p in files if "mixed" in p.name), files[0].name)
    seed = r["protocol"]["seeds"][0]
    with np.load(args.data / "ood" / name) as f:
        truth = {k: f[k] for k in f.files}
    fig, axs = plt.subplots(2, 2, figsize=(15, 9), constrained_layout=True)
    for ax, (key, sl, unit) in zip(
        axs.flat,
        [
            ("v", 6, "m/s"),
            ("a", 9, "m/s²"),
            ("w", 12, "rad/s"),
            ("alpha", 15, "rad/s²"),
        ],
    ):
        mask = (truth["t"] >= 5) & (truth["t"] <= 15)
        ax.plot(
            truth["t"][mask],
            truth[key][mask, 0],
            color="#0f172a",
            linewidth=2,
            label="truth x",
        )
        for method, label, color in [
            (m, LABELS[METHODS.index(m)], COLORS[METHODS.index(m)])
            for m in methods
            if m != "Polynomial"
        ]:
            saved = (
                method if method not in ("LSTM", "TRANSFORMER") else method + f"_{seed}"
            )
            with np.load(args.run / f"ood_{saved}.npz") as f:
                records = f["records"]
                values = f["values"]
            rows = np.where(records[:, 0] == name)[0]
            ix = records[rows, 1].astype(int)
            use = (truth["t"][ix] >= 5) & (truth["t"][ix] <= 15)
            ax.plot(
                truth["t"][ix][use],
                values[rows, sl][use],
                color=color,
                alpha=0.85,
                linewidth=1,
                label=label,
            )
        ax.set_title(
            {
                "v": "World velocity",
                "a": "World acceleration",
                "w": "Body angular velocity",
                "alpha": "Body angular acceleration",
            }[key]
        )
        ax.set_xlabel("time (s)")
        ax.set_ylabel(unit)
        ax.grid(alpha=0.2)
    axs[0, 0].legend(fontsize=8, ncol=2)
    fig.suptitle(
        f"Higher-frequency flight {name}, x component | first model seed {seed} | no time-shift correction",
        fontsize=14,
    )
    fig.savefig(args.output.with_name(args.output.stem + "_traces.png"), dpi=160)
    plt.close(fig)


if __name__ == "__main__":
    main()

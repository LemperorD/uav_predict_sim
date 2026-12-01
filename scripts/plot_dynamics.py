#!/usr/bin/env python3
"""Plot pose-only specific-input estimation and forecast ablations."""
import argparse
import json
from pathlib import Path

import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run", type=Path, required=True)
    parser.add_argument("--replay", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    result = json.loads((args.run / "results.json").read_text())
    flights = result["flights"]
    scenes = list(dict.fromkeys(f["scenario"] for f in flights))
    modes = ["CV", "CA", "zero_torque", "constant", "identified"]
    labels = ["CV", "CA", "zero rotational input", "constant input", "identified input"]
    colors = ["#94a3b8", "#16a34a", "#eab308", "#f97316", "#0284c7"]
    plt.rcParams.update(
        {"font.size": 10, "axes.spines.top": False, "axes.spines.right": False}
    )
    fig, axs = plt.subplots(2, 2, figsize=(15, 10), constrained_layout=True)
    x = np.arange(len(scenes))
    for ax, key, title in [
        (axs[0, 0], "FDE_1s", "1 s endpoint mean distance"),
        (axs[0, 1], "FDE", "2 s endpoint mean distance"),
    ]:
        for j, (mode, label, color) in enumerate(zip(modes, labels, colors)):
            means, stds = [], []
            for scene in scenes:
                values = [
                    f["effective"]["metrics"][mode][key]
                    for f in flights
                    if f["scenario"] == scene
                ]
                means.append(np.mean(values))
                stds.append(np.std(values, ddof=1) if len(values) > 1 else 0)
            ax.bar(
                x + (j - 2) * 0.16,
                means,
                0.15,
                yerr=stds,
                capsize=2,
                label=label,
                color=color,
            )
        ax.set_xticks(x, scenes, rotation=20, ha="right")
        ax.set_ylabel("m")
        ax.set_title(title)
        ax.grid(axis="y", alpha=0.2)
    axs[0, 0].legend(fontsize=8)
    seed = result["protocol"]["seeds"][0]
    scene = "aggressive" if "aggressive" in scenes else scenes[0]
    true = np.genfromtxt(args.run / f"{scene}_{seed}.csv", delimiter=",", names=True)
    est = np.genfromtxt(
        args.run / f"{scene}_{seed}_effective_estimates.csv", delimiter=",", names=True
    )
    ax = axs[1, 0]
    ax.plot(true["t"], true["truth_c"], label="true c", color="#0f172a")
    ax.plot(est["t"], est["estimate_c"], label="causal estimate", color=colors[-1])
    ax.fill_between(
        est["t"],
        est["estimate_c"] - 2 * est["std_c"],
        est["estimate_c"] + 2 * est["std_c"],
        alpha=0.15,
        color=colors[-1],
        label="local +/-2 std (uncalibrated)",
    )
    ax.set_title(f"{scene}, seed {seed}: specific thrust")
    ax.set_xlabel("time (s)")
    ax.set_ylabel("m/s²")
    ax.legend(fontsize=8)
    ax.grid(alpha=0.2)
    ax = axs[1, 1]
    if args.replay:
        replay = json.loads((args.replay / "results.json").read_text())
        for mode, label, color in zip(modes, labels, colors):
            values = replay["metrics"][mode]["step_DE"]
            ax.plot(
                0.1 * np.arange(1, len(values) + 1), values, label=label, color=color
            )
        ax.set_title("Recorded ROS poses: mean distance vs horizon")
        ax.set_xlabel("horizon (s)")
        ax.set_ylabel("m")
        ax.legend(fontsize=8)
    else:
        for k, color in zip("xyz", colors):
            ax.plot(true["t"], true["truth_alpha" + k], color=color, label="true " + k)
            ax.plot(
                est["t"],
                est["estimate_u" + k],
                color=color,
                linestyle="--",
                alpha=0.7,
                label="estimated " + k,
            )
        ax.set_title("Effective angular acceleration")
        ax.set_xlabel("time (s)")
        ax.set_ylabel("rad/s²")
        ax.legend(fontsize=8)
    ax.grid(alpha=0.2)
    protocol = result["protocol"]
    fig.suptitle(
        f"Pose-only dynamics | {1/protocol['dt']:g} Hz | {protocol['position_std']:g} m / {protocol['attitude_std']:g} rad noise | bars: noise-seed mean +/- SD",
        fontsize=14,
    )
    args.output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(args.output, dpi=160)
    plt.close(fig)
    # Detail figure shows rotational-input signal/noise and conditional torque.
    fig, axs = plt.subplots(2, 2, figsize=(15, 9), constrained_layout=True)
    for i, scene in enumerate([s for s in ["gentle", "aggressive"] if s in scenes]):
        true = np.genfromtxt(
            args.run / f"{scene}_{seed}.csv", delimiter=",", names=True
        )
        est = np.genfromtxt(
            args.run / f"{scene}_{seed}_effective_estimates.csv",
            delimiter=",",
            names=True,
        )
        for k, color in zip("xyz", ["#0284c7", "#ea580c", "#16a34a"]):
            axs[i, 0].plot(
                true["t"], true["truth_alpha" + k], color=color, label="true " + k
            )
            axs[i, 0].plot(
                est["t"],
                est["estimate_u" + k],
                color=color,
                linestyle="--",
                alpha=0.65,
                label="estimated " + k,
            )
        axs[i, 0].set_title(f"{scene}: effective angular acceleration")
        axs[i, 0].set_ylabel("rad/s²")
        axs[i, 0].set_xlabel("time (s)")
        axs[i, 0].legend(ncol=3, fontsize=8)
        axs[i, 0].grid(alpha=0.2)
        row = next(f for f in flights if f["scenario"] == scene and f["seed"] == seed)
        bounded = np.array(row["effective"]["bounded_transition"])
        im = axs[i, 1].imshow(bounded, vmin=-1, vmax=1, cmap="RdBu_r")
        ticks = ["c-g", "alpha_x", "alpha_y", "alpha_z"]
        axs[i, 1].set_xticks(range(4), ticks)
        axs[i, 1].set_yticks(range(4), ticks)
        axs[i, 1].set_title(f"{scene}: deployed input association (not causal)")
        for ii in range(4):
            for jj in range(4):
                axs[i, 1].text(
                    jj,
                    ii,
                    f"{bounded[ii,jj]:.2f}",
                    ha="center",
                    va="center",
                    color="white" if abs(bounded[ii, jj]) > 0.65 else "black",
                )
        fig.colorbar(im, ax=axs[i, 1], shrink=0.75)
    fig.savefig(args.output.with_name(args.output.stem + "_rotation.png"), dpi=160)
    plt.close(fig)


if __name__ == "__main__":
    main()

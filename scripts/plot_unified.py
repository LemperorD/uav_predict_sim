#!/usr/bin/env python3
"""Plot and analyze the unified dual-platform benchmark (outputs/unified_20261208).

Figures (written to <output>/figures/):
  01_method_bars.png        FDE 2s / ADE 1s per method, two platforms, bootstrap CI
  02_horizon_curves.png     ADE & FDE vs horizon (0.5/1/2 s), per platform
  03_cross_platform.png     FDE 2s synthetic vs PX4 scatter (platform dependence)
  04_split_heatmaps.png     synthetic methods x splits, PX4 methods x levels
  05_gp_calibration.png     GP coverage-90/NLL vs horizon, per platform
  06_paired_intent.png      paired bootstrap: intent minus baselines (FDE 2s)
Also writes <output>/analysis_metrics.json with all numbers used in the analysis.
"""

import argparse
import csv
import json
import os
from collections import defaultdict
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
os.environ.setdefault("MPLCONFIGDIR", str(ROOT / ".cache" / "mpl"))
import matplotlib

matplotlib.use("Agg")
from matplotlib import font_manager
import matplotlib.pyplot as plt

for font_path in ("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
                  "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc"):
    if Path(font_path).is_file():
        font_manager.fontManager.addfont(font_path)

plt.rcParams.update({
    "font.sans-serif": ["Noto Sans CJK JP", "Noto Sans CJK SC", "DejaVu Sans"],
    "axes.unicode_minus": False,
    "figure.dpi": 110,
    "savefig.dpi": 160,
    "axes.grid": True,
    "grid.alpha": 0.25,
    "grid.linewidth": 0.6,
})

METHOD_ORDER = ["ca", "cv", "pose_kf", "dynamics", "refined", "intent_no_trend",
                "gpr", "limm", "gru", "dynamics_gp", "refined_gp", "intent"]
METHOD_COLORS = {
    "intent": "#d62728", "refined_gp": "#1f77b4", "dynamics_gp": "#2ca02c",
    "refined": "#9467bd", "dynamics": "#ff7f0e", "intent_no_trend": "#8c564b",
    "pose_kf": "#17becf", "cv": "#7f7f7f", "ca": "#bcbd22",
    "gpr": "#e377c2", "limm": "#98df8a", "gru": "#9edae5",
}
GP_METHODS = ("gpr", "dynamics_gp", "refined_gp")
HORIZON_LABELS = ("0.5s", "1s", "2s")
SPLIT_ORDER = ("test", "ood", "unseen", "noise")
SPLIT_CN = {"test": "test 已见分布", "ood": "ood 动力学偏移", "unseen": "unseen 全新机动",
            "noise": "noise 双倍噪声", "nominal": "nominal 常规机动", "high": "high 高机动"}
RNG = np.random.default_rng(2718)


def load(path):
    with open(path) as stream:
        return list(csv.DictReader(stream))


def f(value):
    return float(value) if value != "" else float("nan")


def per_flight_summary(path, group_field):
    """flight-macro mean per (group, method) plus bootstrap CI on FDE2."""
    rows = load(path)
    out = defaultdict(dict)
    for row in rows:
        out[(row[group_field], row["method"])] = {k: f(v) for k, v in row.items()
                                                  if k not in (group_field, "method", "flight",
                                                               "family", "windows")}
    return out


def paired_ci(pairs, key="fde_2s_m", resamples=4000):
    """pairs: list of (a, b) per paired unit. Bootstrap mean difference CI."""
    diff = np.asarray([a[key] - b[key] for a, b in pairs])
    draws = diff[RNG.integers(len(diff), size=(resamples, len(diff)))]
    means = draws.mean(axis=1)
    return float(diff.mean()), float(np.quantile(means, .025)), float(np.quantile(means, .975))


def bootstrap_mean_ci(values, resamples=4000):
    values = np.asarray(values)
    means = values[RNG.integers(len(values), size=(resamples, len(values)))].mean(axis=1)
    return float(values.mean()), float(np.quantile(means, .025)), float(np.quantile(means, .975))


def collect_flight_metrics(per_flight, platform, split_values, method, metric):
    """per_flight keys: (split/level, method, flight) -> row dict."""
    return [row[metric] for (group, m, _flight), row in per_flight.items()
            if m == method and group in split_values]


def fig_method_bars(syn, px4, out):
    fig, axes = plt.subplots(2, 1, figsize=(9, 8), sharex=False)
    for ax, (platform, per, groups), title in (
            (axes[0], ("synthetic", syn, SPLIT_ORDER), "数值仿真（test/ood/unseen/noise）"),
            (axes[1], ("px4", px4, ("nominal", "high")), "PX4 + Gazebo（nominal + high）")):
        means, lows, highs = {}, {}, {}
        for m in METHOD_ORDER:
            values = collect_flight_metrics(per, platform, groups, m, "fde_2s_m")
            means[m], lows[m], highs[m] = bootstrap_mean_ci(values)
        x = np.arange(len(METHOD_ORDER))
        ax.bar(x, [means[m] for m in METHOD_ORDER],
               yerr=[np.subtract([means[m] for m in METHOD_ORDER], [lows[m] for m in METHOD_ORDER]),
                     np.subtract([highs[m] for m in METHOD_ORDER], [means[m] for m in METHOD_ORDER])],
               color=[METHOD_COLORS[m] for m in METHOD_ORDER], alpha=.9, capsize=3, zorder=3)
        best = min(METHOD_ORDER, key=lambda m: means[m])
        ax.bar(x[METHOD_ORDER.index(best)], means[best], color=METHOD_COLORS[best], zorder=4)
        ax.annotate(f"最优 {best}\n{means[best]:.2f} m", (x[METHOD_ORDER.index(best)], means[best]),
                    xytext=(x[METHOD_ORDER.index(best)] + .6, means[best] * .8),
                    fontsize=9, color=METHOD_COLORS[best])
        ax.set_xticks(x)
        ax.set_xticklabels(METHOD_ORDER, rotation=30, ha="right", fontsize=9)
        ax.set_ylabel("FDE 2 s（米，95% CI）")
        ax.set_title(f"{title}：2 秒终点误差，按飞行宏平均 + bootstrap 置信区间")
    fig.tight_layout()
    fig.savefig(out / "01_method_bars.png", bbox_inches="tight")
    plt.close(fig)


def fig_horizon_curves(syn, px4, out):
    fig, axes = plt.subplots(2, 2, figsize=(11, 7), sharex=True)
    panels = (("synthetic", syn, SPLIT_ORDER, "数值仿真（4 切分）"),
              ("px4", px4, ("nominal", "high"), "PX4 + Gazebo（2 级别）"))
    for column, (platform, per, groups, title) in enumerate(panels):
        for row_index, metric in enumerate(("ade", "fde")):
            ax = axes[row_index][column]
            for m in METHOD_ORDER:
                ys = []
                for label in HORIZON_LABELS:
                    values = collect_flight_metrics(per, platform, groups, m, f"{metric}_{label}_m")
                    ys.append(np.nanmean(values))
                ax.plot([.5, 1., 2.], ys, marker="o", ms=4, lw=1.6,
                        color=METHOD_COLORS[m], label=m)
            ax.set_title(f"{title} — {metric.upper()} 随预测时域")
            ax.set_ylabel(f"{metric.upper()}（米）")
            ax.set_xlabel("预测时域（秒）")
            ax.set_xticks([.5, 1., 2.])
            if row_index == 0 and column == 1:
                ax.legend(ncol=2, fontsize=8, loc="upper left", framealpha=.95)
    fig.tight_layout()
    fig.savefig(out / "02_horizon_curves.png", bbox_inches="tight")
    plt.close(fig)


def fig_cross_platform(syn, px4, out):
    fig, ax = plt.subplots(figsize=(7, 6))
    syn_mean, px4_mean = {}, {}
    for m in METHOD_ORDER:
        syn_mean[m] = np.nanmean(collect_flight_metrics(syn, "synthetic", SPLIT_ORDER, m, "fde_2s_m"))
        px4_mean[m] = np.nanmean(collect_flight_metrics(px4, "px4", ("nominal", "high"), m, "fde_2s_m"))
    for m in METHOD_ORDER:
        ax.scatter(syn_mean[m], px4_mean[m], s=90, color=METHOD_COLORS[m], zorder=3)
        ax.annotate(m, (syn_mean[m], px4_mean[m]), xytext=(4, 4), textcoords="offset points", fontsize=9)
    limit = max(max(syn_mean.values()), max(px4_mean.values())) * 1.05
    ax.plot([0, limit], [0, limit], ls="--", color=".5", lw=1, label="y = x")
    ax.set_xlim(0, limit)
    ax.set_ylim(0, limit)
    ax.set_xlabel("合成套件 FDE 2s（米）")
    ax.set_ylabel("PX4 + Gazebo FDE 2s（米）")
    ax.set_title("跨平台一致性：两平台 FDE 2s 散点")
    ax.legend()
    fig.tight_layout()
    fig.savefig(out / "03_cross_platform.png", bbox_inches="tight")
    plt.close(fig)


def fig_heatmaps(syn, px4, out):
    fig, axes = plt.subplots(1, 2, figsize=(11, 4.6))
    for ax, (title, rows, x_groups, y_order) in (
            (axes[0], ("合成：方法 × 切分 FDE 2s", syn, SPLIT_ORDER, METHOD_ORDER),
             ),
            (axes[1], ("PX4：方法 × 级别 FDE 2s", px4, ("nominal", "high"), METHOD_ORDER))):
        matrix = np.full((len(y_order), len(x_groups)), np.nan)
        for i, m in enumerate(y_order):
            for j, group in enumerate(x_groups):
                values = collect_flight_metrics(rows, "synthetic" if "切分" in title else "px4",
                                                (group,), m, "fde_2s_m")
                if values:
                    matrix[i, j] = np.nanmean(values)
        image = ax.imshow(matrix, cmap="YlOrRd", aspect="auto")
        ax.set_xticks(range(len(x_groups)))
        ax.set_xticklabels([SPLIT_CN[g] for g in x_groups], fontsize=9)
        ax.set_yticks(range(len(y_order)))
        ax.set_yticklabels(y_order, fontsize=9)
        for i in range(len(y_order)):
            for j in range(len(x_groups)):
                if np.isfinite(matrix[i, j]):
                    ax.text(j, i, f"{matrix[i, j]:.2f}", ha="center", va="center",
                            fontsize=8, color="black" if matrix[i, j] < np.nanmax(matrix) * .6 else "white")
        ax.set_title(title)
        fig.colorbar(image, ax=ax, fraction=.046, pad=.04, label="FDE 2s（米）")
    fig.tight_layout()
    fig.savefig(out / "04_split_heatmaps.png", bbox_inches="tight")
    plt.close(fig)


def fig_gp_calibration(syn, px4, out):
    fig, axes = plt.subplots(1, 2, figsize=(10, 4.4))
    for ax, (platform, per, groups, title) in (
            (axes[0], ("synthetic", syn, SPLIT_ORDER, "数值仿真（4 切分宏平均）")),
            (axes[1], ("px4", px4, ("nominal", "high"), "PX4 + Gazebo（2 级别宏平均）"))):
        for m in GP_METHODS:
            cov, nll = [], []
            for label in HORIZON_LABELS:
                cov.append(np.nanmean(collect_flight_metrics(per, platform, groups, m,
                                                             f"coverage_90_{label}")))
                nll.append(np.nanmean(collect_flight_metrics(per, platform, groups, m,
                                                             f"pose_nll_{label}")))
            ax.plot([.5, 1., 2.], [c * 100 for c in cov], marker="o", ms=5, lw=1.8,
                    color=METHOD_COLORS[m], label=f"{m} coverage")
            ax2 = ax.twinx()
            ax2.plot([.5, 1., 2.], nll, marker="s", ms=4, lw=1.2, ls=":", color=METHOD_COLORS[m],
                     alpha=.55, label=f"{m} NLL")
            ax2.set_ylabel("平均 NLL（点线）")
        ax.axhline(90, color=".3", ls="--", lw=1)
        ax.annotate("90% 标定目标", (.55, 91), fontsize=8, color=".3")
        ax.set_ylim(0, 105)
        ax.set_xticks([.5, 1., 2.])
        ax.set_xlabel("预测时域（秒）")
        ax.set_ylabel("90% 覆盖率（%）")
        ax.set_title(title)
        lines = ax.get_lines() + ax2.get_lines()
        ax.legend(lines[:3] + ax2.get_lines(), [ln.get_label() for ln in lines[:3] + ax2.get_lines()],
                  fontsize=8, loc="center right")
    fig.tight_layout()
    fig.savefig(out / "05_gp_calibration.png", bbox_inches="tight")
    plt.close(fig)


def fig_paired_intent(syn, px4, base):
    out = base / "figures"
    baselines = ("refined", "intent_no_trend", "dynamics_gp", "refined_gp")
    rows = []
    for platform, per, groups in (("synthetic", syn, SPLIT_ORDER), ("px4", px4, ("nominal", "high"))):
        for baseline in baselines:
            pairs = []
            flights = {r["flight"] for r in load(per_path(platform, base))
                       if r["split" if platform == "synthetic" else "level"] in groups}
            for group in groups:
                for flight in sorted(flights):
                    key_intent = (group, "intent", flight)
                    key_base = (group, baseline, flight)
                    if key_intent in per and key_base in per:
                        pairs.append((per[key_intent], per[key_base]))
            if not pairs:
                continue
            mean, low, high = paired_ci(pairs, "fde_2s_m")
            rows.append((platform, baseline, mean, low, high, len(pairs)))
    fig, ax = plt.subplots(figsize=(8.4, 3.6))
    y = np.arange(len(rows))
    for (platform, baseline, mean, low, high, n), yi in zip(rows, y):
        color = METHOD_COLORS["intent"] if mean < 0 else ".55"
        ax.errorbar(mean, yi, xerr=[[mean - low], [high - mean]], fmt="o", ms=6, color=color, capsize=4)
        ax.axvline(0, color=".4", lw=.8)
        ax.annotate(f"{mean:+.2f} m", (mean, yi), xytext=(4, 0), textcoords="offset points",
                    va="center", fontsize=9)
    ax.set_yticks(y)
    ax.set_yticklabels([f"{'合成' if p == 'synthetic' else 'PX4'} · intent − {b}\n（n={n} 飞行配对）"
                        for p, b, _, _, _, n in rows], fontsize=9)
    ax.set_xlabel("FDE 2s 配对差值（米，bootstrap 95% CI；负 = intent 更优）")
    ax.set_title("intent 相对各基线的配对优势（同飞行窗口配对）")
    fig.tight_layout()
    fig.savefig(out / "06_paired_intent.png", bbox_inches="tight")
    plt.close(fig)
    return rows


def per_path(platform, base):
    return base / ("synthetic" if platform == "synthetic" else "px4") / "per_flight.csv"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=ROOT / "outputs/unified_20261208")
    parser.add_argument("--show", action="store_true", help="open figures instead of saving")
    args = parser.parse_args()
    out = args.output
    figures = out / "figures"
    figures.mkdir(exist_ok=True)

    syn_raw = load(out / "synthetic" / "per_flight.csv")
    px4_raw = load(out / "px4" / "per_flight.csv")
    syn = defaultdict(dict)
    for row in syn_raw:
        syn[(row["split"], row["method"], row["flight"])] = {k: f(v) for k, v in row.items()
                                                             if k not in ("split", "method", "flight",
                                                                          "family", "windows")}
    px4 = defaultdict(dict)
    for row in px4_raw:
        px4[(row["level"], row["method"], row["flight"])] = {k: f(v) for k, v in row.items()
                                                             if k not in ("level", "method", "flight",
                                                                          "family", "windows")}
    fig_method_bars(syn, px4, figures)
    fig_horizon_curves(syn, px4, figures)
    fig_cross_platform(syn, px4, figures)
    fig_heatmaps(syn, px4, figures)
    fig_gp_calibration(syn, px4, figures)
    paired = fig_paired_intent(syn, px4, out)

    # ---- analysis metrics dump ----
    stats = {"paired_intent_vs_baseline_fde2s": [
        dict(platform=p, baseline=b, mean=m, ci95=[l, h], pairs=n) for p, b, m, l, h, n in paired]}
    for platform, per, groups, gfield in (("synthetic", syn, SPLIT_ORDER, "split"),
                                          ("px4", px4, ("nominal", "high"), "level")):
        overall, by_group, per_family = {}, {}, defaultdict(list)
        for m in METHOD_ORDER:
            values = collect_flight_metrics(per, platform, groups, m, "fde_2s_m")
            overall[m] = bootstrap_mean_ci(values)
            for group in groups:
                by_group[(m, group)] = bootstrap_mean_ci(
                    collect_flight_metrics(per, platform, (group,), m, "fde_2s_m"))
        raw = syn_raw if platform == "synthetic" else px4_raw
        for row in raw:
            if row[gfield] in groups:
                per_family[(row["method"], row[gfield], row["family"])].append(f(row["fde_2s_m"]))
        stats[f"{platform}_fde2s_overall"] = {m: v for m, v in overall.items()}
        stats[f"{platform}_fde2s_by_group"] = {
            f"{m}@{g}": v for (m, g), v in sorted(by_group.items())}
        stats[f"{platform}_fde2s_by_family"] = {
            f"{m}@{g}@{fm}": float(np.mean(v)) for (m, g, fm), v in sorted(per_family.items())}
    # relative improvements
    for platform, per, groups in (("synthetic", syn, SPLIT_ORDER), ("px4", px4, ("nominal", "high"))):
        rel = {}
        for a, b in (("intent", "refined"), ("intent", "refined_gp"),
                     ("intent", "intent_no_trend")):
            va = np.nanmean(collect_flight_metrics(per, platform, groups, a, "fde_2s_m"))
            vb = np.nanmean(collect_flight_metrics(per, platform, groups, b, "fde_2s_m"))
            rel[f"{a}_vs_{b}"] = float((vb - va) / vb)
        stats[f"{platform}_relative_improvement"] = rel
    (out / "analysis_metrics.json").write_text(json.dumps(stats, indent=2, allow_nan=False) + "\n")
    print(f"figures written to {figures}")
    for p, b, m, l, h, n in paired:
        print(f"  intent-{b:18s} {p:9s} {m:+7.3f} m  CI [{l:+.3f}, {h:+.3f}]  (n={n})")


if __name__ == "__main__":
    main()

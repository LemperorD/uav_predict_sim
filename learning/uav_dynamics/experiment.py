"""Pose-only causal replay, physical synthetic flights and auditable metrics."""
import argparse
from dataclasses import asdict
import hashlib
import json
from pathlib import Path
import time

import numpy as np

from .estimator import Config, DynamicsEstimator
from .geometry import exp, matrix, quaternion, log

POSE = ["measurement_" + a for a in "xyz"] + ["measurement_q" + a for a in "wxyz"]
SCENARIOS = ["hover", "vertical", "gentle", "aggressive", "yaw_spin", "thrust_step"]
MODES = ["CV", "CA", "zero_torque", "constant", "identified"]
J = np.array([1.0, 1.15, 1.8])


def truth_at(t, scenario):
    """Analytic attitude/rates/accelerations, then Euler's exact inverse dynamics.

    Translation is separately forward integrated from c*R*e3-g*e3. No drag,
    rotor feasibility, actuator lag or position controller is imposed.
    """
    scale = 0.0 if scenario in ("hover", "vertical") else 1.0
    f = 1.4 if scenario == "aggressive" else 0.6
    amps = np.array([0.18, 0.14, 0.5]) * scale
    freqs = np.array([f, 0.8 * f, 0.7 * f])
    angles = amps * np.sin(freqs * t)
    rates = amps * freqs * np.cos(freqs * t)
    accels = -amps * freqs ** 2 * np.sin(freqs * t)
    if scenario == "yaw_spin":
        angles[2], rates[2], accels[2] = t, 1.0, 0.0
    phi, theta, psi = angles
    pd, td, yd = rates
    pdd, tdd, ydd = accels
    cp, sp, ct, st = np.cos(phi), np.sin(phi), np.cos(theta), np.sin(theta)
    r = exp([0, 0, psi]) @ exp([0, theta, 0]) @ exp([phi, 0, 0])
    w = np.array([pd - yd * st, td * cp + yd * sp * ct, -td * sp + yd * cp * ct])
    alpha = np.array(
        [
            pdd - ydd * st - yd * ct * td,
            tdd * cp
            - td * sp * pd
            + ydd * sp * ct
            + yd * cp * pd * ct
            - yd * sp * st * td,
            -tdd * sp
            - td * cp * pd
            + ydd * cp * ct
            - yd * sp * pd * ct
            - yd * cp * st * td,
        ]
    )
    c = 9.8
    if scenario != "hover":
        c += 0.7 * np.sin(0.8 * t)
    if scenario == "thrust_step" and t >= 10.0:
        c += 1.5
    mu = alpha + np.cross(w, J * w) / J
    return r, w, alpha, c, mu


def synthetic(
    scenario, seed, duration=24.0, dt=0.02, position_std=0.15, attitude_std=0.05
):
    t = np.arange(round(duration / dt) + 1) * dt
    p, v = np.array([0.0, 0.0, 3.0]), np.zeros(3)
    rng = np.random.default_rng(seed)
    columns = {
        k: []
        for k in ["t"]
        + POSE
        + ["truth_" + a for a in "xyz"]
        + ["truth_v" + a for a in "xyz"]
        + ["truth_q" + a for a in "wxyz"]
        + ["truth_w" + a for a in "xyz"]
        + ["truth_alpha" + a for a in "xyz"]
        + ["truth_mu" + a for a in "xyz"]
        + ["truth_c"]
    }
    for index, stamp in enumerate(t):
        r, w, alpha, c, mu = truth_at(stamp, scenario)
        if index:
            # Fine-step midpoint force integration, independent of EKF dynamics.
            h = dt / 10
            for j in range(10):
                middle = stamp - dt + (j + 0.5) * h
                rm, _, _, cm, _ = truth_at(middle, scenario)
                a = cm * rm[:, 2] - [0, 0, 9.8]
                p += h * v + 0.5 * h * h * a
                v += h * a
        mp = p + rng.normal(0, position_std, 3)
        mq = quaternion(r @ exp(rng.normal(0, attitude_std, 3)))
        row = [stamp, *mp, *mq, *p, *v, *quaternion(r), *w, *alpha, *mu, c]
        for k, x in zip(columns, row):
            columns[k].append(x)
    return {k: np.array(v) for k, v in columns.items()}


def read_csv(path):
    d = np.genfromtxt(path, delimiter=",", names=True, ndmin=1)
    needed = ["t"] + POSE + ["truth_" + a for a in "xyz"]
    if not set(needed) <= set(d.dtype.names or []):
        raise ValueError(f"{path}: missing columns {needed}")
    result = {k: np.asarray(d[k]) for k in d.dtype.names}
    if (
        len(d) < 2
        or not np.isfinite(np.column_stack([result[k] for k in needed])).all()
        or not np.all(np.diff(result["t"]) > 0)
    ):
        raise ValueError(f"{path}: nonfinite poses/truth or invalid timestamps")
    return result


def write_csv(path, data):
    np.savetxt(
        path,
        np.column_stack(list(data.values())),
        delimiter=",",
        comments="",
        header=",".join(data),
        fmt="%.15g",
    )


def replay(data, config, horizon=2.0, origin_interval=0.2):
    estimator = DynamicsEstimator(config)
    t = data["t"]
    positions = np.column_stack([data[k] for k in POSE[:3]])
    quats = np.column_stack([data[k] for k in POSE[3:]])
    target = np.column_stack([data["truth_" + a] for a in "xyz"])
    step = 0.1
    count = round(horizon / step)
    if horizon < step or count < 1 or abs(count * step - horizon) > 1e-8:
        raise ValueError("Horizon must be a positive multiple of .1 s")
    errors = {m: [] for m in MODES}
    angle_errors = {m: [] for m in MODES}
    timings, forecast_timings, origins, estimates, indices = [], [], [], [], []
    next_origin = t[0] + config.warmup
    for i, (stamp, p, q) in enumerate(zip(t, positions, quats)):
        begin = time.perf_counter()
        estimator.update(stamp, p, q)
        timings.append((time.perf_counter() - begin) * 1000)
        if not estimator.ready:
            continue
        state = estimator.estimate()
        estimates.append(
            np.r_[
                stamp,
                state["position"],
                state["velocity"],
                state["omega"],
                state["specific_thrust"],
                state["rotational_input"],
                state["input_std"],
            ]
        )
        indices.append(i)
        if stamp < next_origin - 1e-8 or stamp + count * step > t[-1] + 1e-9:
            continue
        next_origin = stamp + origin_interval
        origins.append(float(stamp))
        target_t = stamp + step * np.arange(1, count + 1)
        # Truth interpolation is exclusively for labels, after prediction origin.
        future = np.column_stack(
            [np.interp(target_t, t, target[:, k]) for k in range(3)]
        )
        for mode in MODES:
            begin = time.perf_counter()
            forecast = estimator.predict(step, count, mode)
            if mode == "identified":
                forecast_timings.append((time.perf_counter() - begin) * 1000)
            errors[mode].append(np.linalg.norm(forecast["position"] - future, axis=1))
            if all("truth_q" + a in data for a in "wxyz"):
                # Synthetic scoring grid coincides exactly with these future times.
                ti = np.searchsorted(t, target_t - 1e-8)
                qe = np.column_stack([data["truth_q" + a][ti] for a in "wxyz"])
                qe /= np.linalg.norm(qe, axis=1, keepdims=True)
                dots = np.abs(np.sum(forecast["quaternion"] * qe, axis=1))
                angle_errors[mode].append(2 * np.arccos(np.clip(dots, 0, 1)))
    if not origins:
        raise ValueError("No complete forecast windows after warmup")
    metrics = {}
    for m in MODES:
        e = np.array(errors[m])
        metrics[m] = {
            "ADE": float(e.mean()),
            "FDE_1s": float(e[:, 9].mean()) if count >= 10 else None,
            "FDE": float(e[:, -1].mean()),
            "step_DE": e.mean(0).tolist(),
            "origins": len(e),
        }
        if angle_errors[m]:
            metrics[m]["attitude_FDE_rad"] = float(
                np.array(angle_errors[m])[:, -1].mean()
            )
    estimates = np.array(estimates)
    ix = np.array(indices)
    estimation = {}
    for key, cols, names in [
        ("velocity", slice(4, 7), ["truth_v" + a for a in "xyz"]),
        ("omega", slice(7, 10), ["truth_w" + a for a in "xyz"]),
        ("thrust", slice(10, 11), ["truth_c"]),
        (
            "rotational_input",
            slice(11, 14),
            [
                "truth_" + ("alpha" if config.inertia_ratio is None else "mu") + a
                for a in "xyz"
            ],
        ),
    ]:
        if set(names) <= set(data):
            true = np.column_stack([data[k][ix] for k in names])
            estimation[key + "_RMSE"] = float(
                np.sqrt(np.mean(np.sum((estimates[:, cols] - true) ** 2, axis=1)))
            )
    estimation["position_RMSE"] = float(
        np.sqrt(np.mean(np.sum((estimates[:, 1:4] - target[ix]) ** 2, axis=1)))
    )
    relation = estimator.relation
    meta = {
        "config": asdict(config),
        "metrics": metrics,
        "estimation": estimation,
        "relation_A": relation.a.tolist(),
        "bounded_transition": relation.transition().tolist(),
        "relation_samples": relation.count,
        "relation_covariance_condition": float(np.linalg.cond(relation.p)),
        "update_ms_mean": float(np.mean(timings)),
        "update_ms_p95": float(np.percentile(timings, 95)),
        "forecast_ms_mean": float(np.mean(forecast_timings)),
        "origins": origins,
    }
    if "truth_c" in data and all("truth_w" + a in data for a in "xyz"):
        # Noisy finite differences are a diagnostic baseline, not EKF input.
        noisy_a = np.diff(positions, n=2, axis=0) / np.diff(t)[1:, None] ** 2
        b3 = np.array([matrix(q)[:, 2] for q in quats[2:]])
        raw_c = np.sum((noisy_a + [0, 0, config.gravity]) * b3, axis=1)
        raw_w = np.array(
            [
                log(matrix(q0).T @ matrix(q1)) / dt
                for q0, q1, dt in zip(quats[:-1], quats[1:], np.diff(t))
            ]
        )
        raw_alpha = np.diff(raw_w, axis=0) / np.diff(t)[1:, None]
        use = t[2:] >= t[0] + config.warmup
        true_alpha = np.column_stack([data["truth_alpha" + a][2:] for a in "xyz"])
        meta["raw_difference"] = {
            "thrust_RMSE": float(
                np.sqrt(np.mean((raw_c[use] - data["truth_c"][2:][use]) ** 2))
            ),
            "angular_acceleration_RMSE": float(
                np.sqrt(
                    np.mean(np.sum((raw_alpha[use] - true_alpha[use]) ** 2, axis=1))
                )
            ),
        }
    names = (
        ["t"]
        + ["estimate_" + a for a in "xyz"]
        + ["estimate_v" + a for a in "xyz"]
        + ["estimate_w" + a for a in "xyz"]
        + ["estimate_c"]
        + ["estimate_u" + a for a in "xyz"]
        + ["std_" + a for a in ["c", "ux", "uy", "uz"]]
    )
    return meta, dict(zip(names, estimates.T))


def run(args):
    if args.output.exists():
        raise FileExistsError(f"Output already exists: {args.output}")
    args.output.mkdir(parents=True)
    if args.command == "evaluate":
        data = read_csv(args.samples)
        config = Config(
            position_std=args.position_std,
            attitude_std=args.attitude_std,
            inertia_ratio=None
            if args.inertia_ratio is None
            else tuple(args.inertia_ratio),
        )
        result, estimates = replay(data, config, horizon=args.horizon)
        result["source"] = str(args.samples.resolve())
        result["source_sha256"] = hashlib.sha256(args.samples.read_bytes()).hexdigest()
        write_csv(args.output / "estimates.csv", estimates)
    else:
        result = {
            "protocol": {
                "seeds": args.seeds,
                "duration": args.duration,
                "dt": 0.02,
                "horizon": args.horizon,
                "position_std": args.position_std,
                "attitude_std": args.attitude_std,
                "assumed_and_truth_inertia_ratio": J.tolist(),
                "origin_interval": 0.2,
                "truth_force_integration_step": 0.002,
            },
            "flights": [],
        }
        for scene in args.scenarios:
            for seed in args.seeds:
                print(f"Running {scene}, seed {seed}", flush=True)
                data = synthetic(
                    scene,
                    seed,
                    args.duration,
                    position_std=args.position_std,
                    attitude_std=args.attitude_std,
                )
                path = args.output / f"{scene}_{seed}.csv"
                write_csv(path, data)
                flight = {
                    "scenario": scene,
                    "seed": seed,
                    "sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
                }
                for label, j in [("effective", None), ("known_inertia", tuple(J))]:
                    config = Config(
                        position_std=args.position_std,
                        attitude_std=args.attitude_std,
                        inertia_ratio=j,
                    )
                    flight[label], estimates = replay(
                        data, config, horizon=args.horizon
                    )
                    write_csv(
                        args.output / f"{scene}_{seed}_{label}_estimates.csv", estimates
                    )
                result["flights"].append(flight)
        summary = {}
        for label in ["effective", "known_inertia"]:
            summary[label] = {}
            for mode in MODES:
                rows = [f[label]["metrics"][mode] for f in result["flights"]]
                summary[label][mode] = {
                    key: None
                    if rows[0][key] is None
                    else {
                        "mean": float(np.mean([r[key] for r in rows])),
                        "flight_sd": float(np.std([r[key] for r in rows], ddof=1))
                        if len(rows) > 1
                        else 0.0,
                    }
                    for key in ["ADE", "FDE_1s", "FDE"]
                }
        result["summary"] = summary
    result["source_sha256_code"] = {
        p.name: hashlib.sha256(p.read_bytes()).hexdigest()
        for p in Path(__file__).parent.glob("*.py")
    }
    result["numpy_version"] = np.__version__
    (args.output / "results.json").write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n"
    )
    print(
        json.dumps(result.get("summary", result.get("metrics")), indent=2), flush=True
    )


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("command", choices=["run", "evaluate"])
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--samples", type=Path)
    p.add_argument("--duration", type=float, default=24.0)
    p.add_argument("--horizon", type=float, default=2.0)
    p.add_argument("--seeds", type=int, nargs="+", default=[11, 22, 33])
    p.add_argument("--scenarios", nargs="+", choices=SCENARIOS, default=SCENARIOS)
    p.add_argument("--position-std", type=float, default=0.15)
    p.add_argument("--attitude-std", type=float, default=0.05)
    p.add_argument("--inertia-ratio", type=float, nargs=3)
    args = p.parse_args()
    if args.command == "evaluate" and args.samples is None:
        p.error("--samples is required")
    if not np.isfinite(args.duration) or args.duration <= 6:
        p.error("--duration must exceed 6 s")
    if not np.isfinite(args.horizon) or not 0.1 <= args.horizon <= 10:
        p.error("--horizon must be .1 to 10 s")
    Config(
        position_std=args.position_std,
        attitude_std=args.attitude_std,
        inertia_ratio=args.inertia_ratio,
    )
    run(args)


if __name__ == "__main__":
    main()

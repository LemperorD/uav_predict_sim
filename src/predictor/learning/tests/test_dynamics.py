"""Physics, causal estimation and streaming-contract regression tests."""
import copy

import numpy as np
import pytest

from uav_dynamics import Config, DynamicsEstimator
from uav_dynamics.estimator import InputRelation
from uav_dynamics.experiment import synthetic, truth_at
from uav_dynamics.geometry import exp, log, matrix, quaternion


def test_so3_pi_quaternion_sign_and_roundtrip():
    for v in [[0, 0, 0], [np.pi, 0, 0], [0, np.pi, 0], [0, 0, np.pi], [0.3, -0.2, 0.1]]:
        r = exp(v)
        q = quaternion(r)
        np.testing.assert_allclose(matrix(q), r, atol=1e-12)
        np.testing.assert_allclose(matrix(-q), r, atol=1e-12)
        np.testing.assert_allclose(exp(log(r)), r, atol=1e-12)


def test_exact_angular_inverse_dynamics_and_nonidentifiability():
    t, h = 2.0, 1e-5
    r, w, alpha, _, mu = truth_at(t, "yaw_spin")
    rp, wp, *_ = truth_at(t + h, "yaw_spin")
    rm, wm, *_ = truth_at(t - h, "yaw_spin")
    np.testing.assert_allclose(log(rm.T @ rp) / (2 * h), w, atol=1e-8)
    np.testing.assert_allclose((wp - wm) / (2 * h), alpha, atol=1e-8)
    j = np.array([1, 1.15, 1.8])
    np.testing.assert_allclose(mu - np.cross(w, j * w) / j, alpha, atol=1e-12)
    j2 = np.array([1, 1, 1.4])
    mu2 = alpha + np.cross(w, j2 * w) / j2
    assert np.linalg.norm(mu2 - mu) > 0.001
    # Different inertia+torque pairs give exactly the same pose evolution.
    np.testing.assert_allclose(mu2 - np.cross(w, j2 * w) / j2, alpha, atol=1e-12)


def test_noisy_hover_recovers_specific_inputs_without_velocity_measurement():
    data = synthetic("hover", 11, duration=6.0)
    e = DynamicsEstimator()
    for i, t in enumerate(data["t"]):
        e.update(
            t,
            [data["measurement_" + a][i] for a in "xyz"],
            [data["measurement_q" + a][i] for a in "wxyz"],
        )
    s = e.estimate()
    assert e.ready and abs(s["specific_thrust"] - 9.8) < 0.8
    assert np.linalg.norm(s["rotational_input"]) < 0.5
    assert np.linalg.norm(s["velocity"]) < 0.5
    assert s["rotational_input_kind"] == "effective_angular_acceleration"
    assert np.linalg.eigvalsh(e.cov).min() > 0
    assert np.linalg.norm(e.r.T @ e.r - np.eye(3)) < 1e-10


def test_forecast_is_pure_and_prefix_causal():
    e = DynamicsEstimator(Config(warmup=0.3))
    for i in range(31):
        e.update(i * 0.02, [0, 0, 2], [1, 0, 0, 0])
    before = copy.deepcopy(e.__dict__)
    f = e.predict(0.1, 20)
    f2 = e.predict(0.2, 10)
    np.testing.assert_allclose(f["position"][1::2], f2["position"], atol=1e-10)
    np.testing.assert_allclose(f["position"], np.tile([0, 0, 2], (20, 1)), atol=1e-10)
    for k in ["p", "v", "r", "omega", "u", "cov"]:
        np.testing.assert_array_equal(e.__dict__[k], before[k])
    np.testing.assert_array_equal(e.relation.a, before["relation"].a)
    # A cloned prefix yields the same forecast, regardless of later data.
    frozen = copy.deepcopy(e)
    e.update(0.62, [1, 0, 2], [1, 0, 0, 0])
    np.testing.assert_array_equal(frozen.predict(0.1, 20)["position"], f["position"])


def test_validation_gap_reset_and_quaternion_sign_invariance():
    e = DynamicsEstimator(Config(warmup=0.1))
    neg = DynamicsEstimator(Config(warmup=0.1))
    for i in range(20):
        q = quaternion(exp([0, 0, 0.01 * i]))
        e.update(0.02 * i, [0, 0, 2], q)
        neg.update(0.02 * i, [0, 0, 2], (-1) ** i * q)
    np.testing.assert_allclose(e.omega, neg.omega, atol=1e-10)
    old_time = e.time
    for t, p, q in [
        (old_time, [0, 0, 2], [1, 0, 0, 0]),
        (old_time + 0.02, [0, 0, np.nan], [1, 0, 0, 0]),
        (old_time + 0.02, [0, 0, 2], [0, 0, 0, 0]),
    ]:
        with pytest.raises(ValueError):
            e.update(t, p, q)
        assert e.time == old_time
    e.update(2.0, [0, 0, 2], [1, 0, 0, 0])
    assert not e.ready and e.relation.count == 0
    with pytest.raises(ValueError):
        e.predict()
    for cfg in [
        dict(position_std=0),
        dict(inertia_ratio=(1, 1, 10)),
        dict(forgetting=0),
    ]:
        with pytest.raises(ValueError):
            Config(**cfg)


def test_rls_recovers_excited_cross_channel_relation():
    relation = InputRelation(0.999)
    a = np.array(
        [[0.96, 0.08, 0, 0], [-0.08, 0.96, 0, 0], [0, 0, 0.94, 0.1], [0, 0, -0.1, 0.94]]
    )
    rng = np.random.default_rng(3)
    z = np.ones(4)
    for _ in range(2000):
        relation.update(z)
        z = a @ z + rng.normal(0, 0.1, 4)
    np.testing.assert_allclose(relation.a, a, atol=0.025)
    assert np.linalg.svd(relation.transition(), compute_uv=False).max() <= 1 + 1e-12


def test_rigid_body_zero_torque_energy_and_free_fall():
    e = DynamicsEstimator(Config(warmup=0.0, inertia_ratio=(1.0, 1.15, 1.8)))
    e.update(0.0, [0, 0, 2], [1, 0, 0, 0])
    e.c = 0.0
    e.omega = np.array([0.5, -0.4, 0.8])
    inertia = np.array(e.config.inertia_ratio)
    initial_energy = 0.5 * np.dot(inertia * e.omega, e.omega)
    for _ in range(100):
        e._advance(0.01)
    final_energy = 0.5 * np.dot(inertia * e.omega, e.omega)
    assert abs(final_energy - initial_energy) < 1e-6
    np.testing.assert_allclose(e.p, [0, 0, 2.0 - 0.5 * 9.8], atol=1e-10)
    assert np.linalg.norm(e.r.T @ e.r - np.eye(3)) < 1e-10
    assert e.estimate()["rotational_input_kind"] == "conditional_J_inverse_tau"


def test_learned_forecasts_share_control_grid_and_do_not_change_relation():
    e = DynamicsEstimator(Config(warmup=0.1))
    for i in range(201):
        t = 0.02 * i
        e.update(t, [0.1 * np.sin(t), 0.1 * np.cos(t), 2], [1, 0, 0, 0])
    assert e.relation.count >= 20
    before = e.relation.a.copy()
    f = e.predict(0.1, 20)
    f2 = e.predict(0.2, 10)
    np.testing.assert_allclose(f["position"][1::2], f2["position"], atol=1e-10)
    np.testing.assert_array_equal(e.relation.a, before)

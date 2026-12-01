"""Causality, geometry, exact polynomial and checkpoint contracts."""
import copy
import numpy as np
import pytest
import torch

from uav_differentiation import Config, NeuralDifferentiator, StreamingDifferentiator
from uav_differentiation.data import analytic, generate_flight, rotation_derivatives
from uav_differentiation.model import decode_estimate, encode_window, save_model
from uav_dynamics.geometry import exp, quaternion


def window(config):
    t = np.arange(1 - config.history, 1) * config.dt
    p = np.column_stack((1 + 2 * t + 0.5 * 3 * t * t, -t, np.ones(len(t)) * 2))
    q = np.array([quaternion(exp([0, 0, 0.3 * ti + 0.5 * 0.2 * ti * ti])) for ti in t])
    return np.column_stack((p, q))


def test_polynomial_endpoint_derivatives_and_geometry():
    c = Config()
    poses = window(c)
    f, b = encode_window(poses, c)
    s = decode_estimate(poses, b)
    np.testing.assert_allclose(s["velocity"], [2, -1, 0], atol=1e-5)
    np.testing.assert_allclose(s["acceleration"], [3, 0, 0], atol=1e-5)
    np.testing.assert_allclose(s["omega"], [0, 0, 0.3], atol=1e-5)
    np.testing.assert_allclose(s["angular_acceleration"], [0, 0, 0.2], atol=1e-5)
    other = poses.copy()
    other[:, 3:] *= (-1.0) ** np.arange(c.history)[:, None]
    fo, bo = encode_window(other, c)
    np.testing.assert_allclose(fo, f, atol=1e-6)
    np.testing.assert_allclose(bo, b, atol=1e-6)


@pytest.mark.parametrize("kind", ["lstm", "transformer"])
def test_network_skip_checkpoint_stream_and_prefix_causality(kind, tmp_path):
    c = Config(kind=kind, hidden=16, layers=1, history=11)
    model = NeuralDifferentiator(c).eval()
    poses = window(c)
    f, b = encode_window(poses, c)
    output = model(torch.tensor(f)[None], torch.tensor(b)[None])
    np.testing.assert_allclose(output.detach().numpy()[0], b, atol=1e-6)
    loss = model.loss(torch.tensor(f)[None], torch.tensor(b)[None], torch.zeros(1, 18))
    loss.backward()
    assert all(
        p.grad is None or torch.isfinite(p.grad).all() for p in model.parameters()
    )
    path = tmp_path / "model.pt"
    save_model(path, model, {"purpose": "test"})
    runtime = StreamingDifferentiator.from_checkpoint(path)
    for i, pose in enumerate(poses):
        runtime.update(i * c.dt, pose[:3], pose[3:])
    assert runtime.ready
    state = runtime.estimate()
    frozen = copy.deepcopy(runtime)
    runtime.update(c.history * c.dt, [10, 0, 2], [1, 0, 0, 0])
    np.testing.assert_array_equal(frozen.estimate()["velocity"], state["velocity"])
    runtime.update(10.0, [0, 0, 2], [1, 0, 0, 0])
    assert not runtime.ready
    with pytest.raises(ValueError):
        runtime.estimate()
    with pytest.raises(ValueError):
        runtime.update(10.0, [0, 0, 2], [1, 0, 0, 0])


def test_truth_derivative_convergence_and_force_alignment():
    flight, metadata = generate_flight(13, duration=6.0)
    t = flight["t"]
    params = metadata["params"]
    w, a = rotation_derivatives(t, params, h=0.0005)
    np.testing.assert_allclose(w, flight["w"], atol=1e-5)
    np.testing.assert_allclose(a, flight["alpha"], atol=1e-4)
    p, v, acc, r = analytic(t, params)
    force = acc + [0, 0, 9.8]
    c = np.linalg.norm(force, axis=1)
    np.testing.assert_allclose(c[:, None] * r[:, :, 2], force, atol=1e-10)
    h = 1e-4
    np.testing.assert_allclose(
        (analytic(t + h, params)[0] - analytic(t - h, params)[0]) / (2 * h),
        v,
        atol=1e-5,
    )


def test_invalid_windows_and_config():
    for args in [dict(dt=0), dict(history=3), dict(kind="bad")]:
        with pytest.raises(ValueError):
            Config(**args)
    c = Config()
    poses = window(c)
    poses[0, 3:] = 0
    with pytest.raises(ValueError):
        encode_window(poses, c)


def test_manifest_detects_tampered_data(tmp_path):
    from uav_differentiation.data import generate, validate_manifest

    generate(tmp_path / "data", counts=(1, 1, 1, 1), duration=6.0)
    manifest = validate_manifest(tmp_path / "data")
    assert len(manifest["flights"]) == 4
    first = tmp_path / "data" / next(iter(manifest["flights"]))
    first.write_bytes(first.read_bytes() + b"changed")
    with pytest.raises(ValueError, match="SHA256"):
        validate_manifest(tmp_path / "data")


def test_csv_replay_ignores_truth_and_exports_finite_derivatives(tmp_path):
    from uav_differentiation.replay import differentiate

    c = Config(history=11, hidden=16, layers=1)
    model = NeuralDifferentiator(c)
    checkpoint = tmp_path / "model.pt"
    save_model(checkpoint, model, {})
    poses = window(c)
    # The differing truth column must never change inference.
    prefix = (
        ["t"]
        + ["measurement_" + a for a in "xyz"]
        + ["measurement_q" + a for a in "wxyz"]
    )
    for variant in [0, 1]:
        values = np.column_stack(
            (np.arange(c.history) * c.dt, poses, np.full(c.history, variant * 1e8))
        )
        source = tmp_path / f"input{variant}.csv"
        np.savetxt(
            source,
            values,
            delimiter=",",
            comments="",
            header=",".join(prefix + ["truth_x"]),
        )
        meta = differentiate(checkpoint, source, tmp_path / f"out{variant}")
        assert meta["estimates"] == 1
    a = np.genfromtxt(
        tmp_path / "out0/derivatives.csv", delimiter=",", names=True, ndmin=1
    )
    b = np.genfromtxt(
        tmp_path / "out1/derivatives.csv", delimiter=",", names=True, ndmin=1
    )
    for name in a.dtype.names:
        np.testing.assert_array_equal(a[name], b[name])
        assert np.isfinite(a[name]).all()

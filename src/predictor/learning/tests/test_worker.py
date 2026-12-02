"""Unified simulation adapter: sampling, warmup, horizon and reset contracts."""
import numpy as np
import pytest

from worker import Backend
from uav_hybrid.model import Config, Forecaster, save_model


@pytest.mark.parametrize('kind', ['hybrid', 'gru', 'gru_position'])
def test_backend_matches_direct_forecast_and_resets(tmp_path, kind):
    checkpoint = tmp_path / 'model.pt'
    save_model(checkpoint, Forecaster(Config(history=3, fit_points=3, horizon=2), kind), {})
    backend = Backend(kind, checkpoint, .1, 2)
    q = [1., 0., 0., 0.]
    assert len(backend.update(0., [0, 0, 2], q)) == 0
    assert len(backend.update(.05, [0, 0, 2], q)) == 0
    assert len(backend.update(.1, [.1, 0, 2], q)) == 0
    predicted = backend.update(.2, [.2, 0, 2], q)
    np.testing.assert_allclose(predicted, backend.stream.predict())
    assert len(backend.update(.25, [.25, 0, 2], q)) == 0
    assert len(backend.update(1., [1, 0, 2], q)) == 0  # missing observations reset warmup
    backend.reset()
    assert len(backend.update(0., [0, 0, 2], q)) == 0


def test_backend_rejects_incompatible_checkpoint(tmp_path):
    checkpoint = tmp_path / 'model.pt'
    save_model(checkpoint, Forecaster(Config(horizon=2), 'hybrid'), {})
    with pytest.raises(ValueError, match='prediction_step'):
        Backend('hybrid', checkpoint, .05, 2)
    with pytest.raises(ValueError, match='horizon'):
        Backend('hybrid', checkpoint, .1, 3)
    with pytest.raises(ValueError, match='requires a gru checkpoint'):
        Backend('gru', checkpoint, .1, 2)

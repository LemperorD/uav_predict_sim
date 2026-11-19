import numpy as np
import pytest
import torch

from uav_hybrid.data import Flights, read_flight
from uav_hybrid.experiment import generate
from uav_hybrid.model import (Config, Forecaster, baselines, integrate, load_model,
                              objective, prepare, quaternion_matrix, save_model, so3_exp)


def history(config):
    t = torch.arange(1-config.history, 1)*config.dt
    h = torch.zeros(2, config.history, 7)
    h[..., 0] = 1+2*t
    h[..., 2] = 3
    h[..., 3] = 1
    return h


def test_physics_hover_and_ballistic():
    c = Config()
    h = history(c)
    _, p, v, _, r, _ = prepare(h, c)
    thrust = torch.full((2,c.horizon),c.gravity)
    zeros = torch.zeros(2,c.horizon,3)
    output = integrate(p,v,r,thrust,zeros,zeros,c)
    t = torch.arange(1,c.horizon+1)*c.dt
    expected = p[:,None]+v[:,None]*t[None,:,None]
    torch.testing.assert_close(output['position'],expected,atol=2e-5,rtol=1e-5)
    falling = integrate(p,v,r,thrust*0,zeros,zeros,c)
    torch.testing.assert_close(falling['position'][...,2],3-.5*c.gravity*t[None,:].expand(2,-1)**2)


def test_rotation_gradients_and_bounds():
    vector = torch.zeros(3,3,requires_grad=True)
    rotation = so3_exp(vector)
    rotation.sum().backward()
    assert torch.isfinite(vector.grad).all()
    omega = torch.randn(20,3)
    rotation = so3_exp(omega)
    torch.testing.assert_close(rotation.transpose(-1,-2)@rotation,torch.eye(3).expand(20,3,3),atol=1e-6,rtol=1e-6)
    torch.testing.assert_close(torch.linalg.det(rotation),torch.ones(20),atol=1e-6,rtol=1e-6)
    c = Config(); model = Forecaster(c)
    h = history(c)
    result = model(h)
    loss = objective(result,torch.zeros_like(result['position']))
    loss.backward()
    assert all(p.grad is not None and torch.isfinite(p.grad).all() for p in model.parameters())
    assert (result['thrust']>=0).all() and (result['thrust']<=c.max_thrust).all()
    assert (result['rate'].abs()<=c.max_rate).all()
    assert (result['residual'].abs()<=c.max_residual).all()


def test_quaternion_sign_translation_and_checkpoint(tmp_path):
    c = Config(); h = history(c); model = Forecaster(c).eval()
    q = torch.randn(5,4)
    torch.testing.assert_close(quaternion_matrix(q),quaternion_matrix(-q))
    with torch.no_grad():
        result = model(h)['position']
        shifted = h.clone(); shifted[...,:3] += torch.tensor([10.,-8.,4.])
        shifted[...,3:] *= -1
        torch.testing.assert_close(model(shifted)['position'],result+torch.tensor([10.,-8.,4.]),atol=2e-4,rtol=1e-5)
    save_model(tmp_path/'model.pt',model,{'seed':1})
    torch.testing.assert_close(load_model(tmp_path/'model.pt')(h)['position'],result)
    for prediction in baselines(h,c).values():
        assert prediction.shape == (2,c.horizon,3)


def test_data_split_causality_and_validation(tmp_path):
    c = Config(); folder = tmp_path/'data'
    generate(folder,c)
    train = Flights(folder/'train',c)
    test = Flights(folder/'test',c)
    assert set(train.hashes.values()).isdisjoint(test.hashes.values())
    path = test.paths[0]
    time, poses, truth = read_flight(path,c)
    # Inference IO works when labels are unavailable and cannot be read as inputs.
    _, poses_without_truth, no_truth = read_flight(path,c,require_truth=False)
    np.testing.assert_array_equal(poses,poses_without_truth)
    assert no_truth is None
    h,y = test[0]
    torch.testing.assert_close(h,torch.from_numpy(poses[:c.history]))
    torch.testing.assert_close(y,torch.from_numpy(truth[c.history:c.history+c.horizon]))
    malformed = history(c); malformed[0,0,3:] = 0
    with pytest.raises(ValueError): Forecaster(c)(malformed)
    with pytest.raises(ValueError): Config(dt=0)


def test_streaming_parity_gap_reset_and_sampling():
    from uav_hybrid.runtime import StreamingPredictor
    c = Config(); model = Forecaster(c).eval(); runtime = StreamingPredictor(model)
    h = history(c)[0]
    for i, pose in enumerate(h):
        assert runtime.update(100+i*c.dt,pose[:3],pose[3:])
        if i<c.history-1: assert not runtime.ready
    np.testing.assert_allclose(runtime.predict(),model(h[None])['position'][0].detach().numpy(),atol=1e-6)
    assert not runtime.update(100+(c.history-1)*c.dt+.01,[0,0,0],[1,0,0,0])
    assert runtime.update(200,[0,0,0],[1,0,0,0])
    assert not runtime.ready
    with pytest.raises(ValueError): runtime.predict()
    with pytest.raises(ValueError): runtime.update(199,[0,0,0],[1,0,0,0])


def test_matrix_conversion_at_pi():
    from uav_hybrid.experiment import matrix_quaternion
    rotations = so3_exp(torch.tensor([[0.,0.,torch.pi],[torch.pi,0.,0.],[0.,torch.pi,0.],[.1,.2,2.9]]))
    q = torch.tensor(matrix_quaternion(rotations.numpy()))
    torch.testing.assert_close(quaternion_matrix(q),rotations,atol=1e-6,rtol=1e-6)

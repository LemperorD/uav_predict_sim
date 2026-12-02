import numpy as np
import torch
from uav_benchmark.methods import imm_predict, transition, VelocityGRU
from uav_hybrid.model import Config


def test_ct_quarter_circle_and_zero_rate_limit():
    x=np.zeros((2,10)); x[:,3]=1; x[0,9]=1
    y=transition(x,np.pi/2,2)
    np.testing.assert_allclose(y[0,:2],[1,1],atol=1e-10)
    np.testing.assert_allclose(y[0,3:5],[0,1],atol=1e-10)
    np.testing.assert_allclose(y[1,:2],[np.pi/2,0],atol=1e-10)


def test_position_only_imm_and_independent_batch():
    h=np.zeros((2,151,7)); t=np.arange(151)*.02
    h[...,:3]=t[None,:,None]*np.array([1,.2,-.1]); h[...,3]=1
    expected=(3+np.arange(1,21)*.1)[:,None]*np.array([1,.2,-.1])
    output=imm_predict(h)
    np.testing.assert_allclose(output[0],expected,atol=.08)
    # Quaternion is not an observation for position-only IMM.
    h[1,:,3:]=np.random.default_rng(1).normal(size=(151,4))
    np.testing.assert_allclose(imm_predict(h),output,atol=1e-12)
    h[1,:,0]+=100
    shifted=imm_predict(h)
    np.testing.assert_allclose(shifted[0],output[0],atol=1e-12)
    np.testing.assert_allclose(shifted[1],output[1]+[100,0,0],atol=1e-8)


def test_velocity_gru_initial_integral_and_no_attitude_input():
    c=Config(history=31,horizon=20)
    model=VelocityGRU(c)
    h=torch.zeros(2,31,7); h[...,3]=1
    h[...,0]=torch.arange(31)*.1
    output=model(h)['position']
    torch.testing.assert_close(output[...,0],(3+torch.arange(1,21)*.1).repeat(2,1),atol=1e-5,rtol=1e-5)
    h[1,:,3:]=torch.randn(31,4)
    torch.testing.assert_close(model(h)['position'],output)


def test_metric_macro_rmse_and_grouped_noise():
    from uav_benchmark.experiment import metrics
    class Data:
        y=np.zeros((3,20,3))
        groups=['a','a','b']
        def __len__(self): return 3
    pred=np.zeros((3,20,3)); pred[:2,:,0]=1; pred[2,:,0]=3
    scores=metrics(pred,Data())
    assert scores['FDE_2s']==2
    np.testing.assert_allclose(scores['RMSE_2s'],np.sqrt(5))
    pred[0,0,0]=np.nan
    import pytest
    with pytest.raises(ValueError): metrics(pred,Data())


def test_formal_checkpoint_reload(tmp_path):
    from dataclasses import asdict
    from uav_benchmark.inference import load
    from uav_hybrid.model import Forecaster
    from uav_limm.config import ModelConfig
    from uav_limm.limm import LIMM
    c=Config(history=31,horizon=20,hidden=8)
    h=torch.zeros(2,31,7); h[...,3]=1; h[...,0]=torch.arange(31)*.1
    for name,kind in [('GRU-P','gru_position'),('GRU-Pose','gru'),('Hybrid-Reference','hybrid'),('Velocity-GRU',None),('LIMM-Adapted',None)]:
        cfg=ModelConfig(observation=31,horizon=20,dt=.1,hidden=8,heads=2,layers=1,feedforward=16) if name=='LIMM-Adapted' else c
        model=(LIMM(cfg) if name=='LIMM-Adapted' else VelocityGRU(c) if name=='Velocity-GRU' else Forecaster(c,kind)).eval()
        path=tmp_path/(name+'.pt')
        torch.save({'name':name,'config':asdict(cfg),'state_dict':model.state_dict()},path)
        with torch.inference_mode():
            expected=(model(h[...,:3]-h[:,:1,:3])['positions']+h[:,:1,:3] if name=='LIMM-Adapted' else model(h)['position'])
            torch.testing.assert_close(load(path)(h),expected)

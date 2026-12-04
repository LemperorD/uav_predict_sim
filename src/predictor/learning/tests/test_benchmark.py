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


def test_complex_maneuvers_reproducible_rotation_and_integration():
    from uav_benchmark.scenarios import simulate, FAMILIES
    endpoints=[]
    for family in FAMILIES:
        data, meta=simulate(17,family,6.)
        assert np.isfinite(data['truth']).all()
        np.testing.assert_allclose(data['rotation'].transpose(0,2,1)@data['rotation'],
                                   np.broadcast_to(np.eye(3),data['rotation'].shape),atol=1e-10)
        assert np.max(np.linalg.norm(data['body_rate'],axis=1)) <= 2.500001
        # Forward positions and velocities agree at observation rate (no teleportation).
        np.testing.assert_allclose(np.diff(data['truth'],axis=0)/.02,
                                   .5*(data['velocity'][:-1]+data['velocity'][1:]),atol=.002)
        endpoints.append(data['truth'][-1])
    assert len(np.unique(np.round(endpoints,4),axis=0))==len(FAMILIES)
    again,_=simulate(17,FAMILIES[0],6.)
    original,_=simulate(17,FAMILIES[0],6.)
    np.testing.assert_array_equal(again['truth'],original['truth'])


def test_complex_split_noise_grouping_and_windows(tmp_path):
    import json
    from uav_benchmark.scenarios import generate_complex
    from uav_benchmark.experiment import Windows, sha
    root=tmp_path/'data'
    generate_complex(root,6.,dict(train=1,val=1,test=1,ood=1))
    manifest=json.loads((root/'manifest.json').read_text())
    hashes={}
    for name,meta in manifest['flights'].items():
        path=root/meta['split']/(name+'.npz')
        assert sha(path)==meta['sha256']
        assert hashes.setdefault(meta['truth_sha256'],meta['split'])==meta['split']
    files=sorted((root/'test').glob('*.npz'))
    a,b=map(np.load,files[:2])
    np.testing.assert_array_equal(a['truth'],b['truth'])
    assert not np.array_equal(a['pose'],b['pose'])
    ds=Windows(root,'test')
    assert ds.x.shape==(18,151,7)
    np.testing.assert_allclose(ds.y[0],a['truth'][155:251:5],rtol=1e-6)


def test_classical_resume_reuses_and_recomputes_exports(tmp_path):
    import json
    import os
    import subprocess
    import sys
    from uav_benchmark.scenarios import generate_complex
    data=tmp_path/'data'; run=tmp_path/'run'
    generate_complex(data,6.,dict(train=1,val=1,test=1,ood=1))
    command=[sys.executable,'-m','uav_benchmark.classical','--data',str(data),'--output',str(run)]
    env=dict(os.environ,OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1')
    subprocess.run(command,env=env,check=True,capture_output=True)
    expected=json.loads((run/'results.json').read_text())
    protocol=json.loads((run/'protocol.json').read_text()); protocol['status']='running'
    (run/'protocol.json').write_text(json.dumps(protocol))
    preserved=run/'predictions/CV_0_test.csv.gz'; saved=preserved.read_bytes()
    # Truncate a completed dynamics file as if the process died during export.
    (run/'predictions/Dynamics-Const_0_ood.csv.gz').write_bytes(b'\x1f\x8b')
    subprocess.run(command+['--resume'],env=env,check=True,capture_output=True)
    actual=json.loads((run/'results.json').read_text())
    def close(left,right):
        if isinstance(left,dict):
            assert left.keys()==right.keys()
            for key in left: close(left[key],right[key])
        else:
            # Float32 CV/CA scoring and float64 CSV reload may round differently.
            np.testing.assert_allclose(left,right,rtol=1e-6,atol=1e-6)
    for name in expected:
        close(expected[name]['scores'],actual[name]['scores'])
    assert preserved.read_bytes()==saved
    assert json.loads((run/'protocol.json').read_text())['status']=='complete'

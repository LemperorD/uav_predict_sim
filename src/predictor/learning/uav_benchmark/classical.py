"""Reproduce classical predictors on complex independent simulated flights.

PYTHONPATH=src/predictor/learning .venv-limm/bin/python -m uav_benchmark.classical
  --data outputs/complex_data --output outputs/complex_classical
"""
import argparse
import csv
import gzip
import json
from pathlib import Path
import subprocess
import time
import numpy as np
import torch
from uav_hybrid.model import Config, baselines
from uav_dynamics.estimator import Config as DynamicsConfig, DynamicsEstimator
from .experiment import ROOT, Windows, sha, write_json, metrics, export, pose_predict
from .methods import imm_predict
from .scenarios import generate_complex


def dynamics(ds, thrust_rw, continuous=False):
    """Share each causal filter replay across forecast modes, never across windows."""
    modes = ('constant','zero_torque','identified') if continuous else ('constant','zero_torque')
    curves={m:[] for m in modes}
    config=DynamicsConfig(warmup=2.999,thrust_rw=thrust_rw,inertia_ratio=None)
    if not continuous:
        for index, window in enumerate(ds.x):
            model=DynamicsEstimator(config)
            for j, pose in enumerate(window): model.update(j*.02,pose[:3],pose[3:])
            for mode in modes: curves[mode].append(model.predict(.1,20,mode=mode)['position'])
            if (index+1)%500 == 0: print(f'dynamics {index+1}/{len(ds)}',flush=True)
    else:
        # Windows are file-major, time-major; retain causal state for each flight.
        for path in ds.paths:
            data=np.load(path); model=DynamicsEstimator(config)
            origins=set(range(150,len(data['t'])-100,10))
            for j, pose in enumerate(data['pose']):
                model.update(float(data['t'][j]-data['t'][0]),pose[:3],pose[3:])
                if j in origins:
                    for mode in modes: curves[mode].append(model.predict(.1,20,mode=mode)['position'])
    return {mode:np.asarray(value) for mode,value in curves.items()}


def report(output, results, continuous, manifest):
    lines=['# 复杂轨迹传统 baseline 复现（2026-12-03）','',
      '含噪位置/姿态输入；50 Hz；未来2秒20点；每0.2秒一个起点。单位m。',
      '主表每个起点重置并仅重放3秒历史；CV/CA使用该窗口的10 Hz子集。',
      '传统方法无需离线训练，所有参数仅按验证集1秒FDE选择。',
      '轨迹为理想姿态跟踪及平移动力学前向积分，不是电机/旋翼或视觉渲染仿真。','',
      f"各划分独立飞行数：{manifest['counts']}；每条{manifest['duration']}秒；测试每条3个噪声版本。",
      '先飞行内平均，再等权平均飞行；95%区间按独立飞行聚类bootstrap，2000次。','']
    for title, table in [('固定3秒历史',results),('连续运行（可使用全部已发生历史）',continuous)]:
        lines+=['## '+title,'']
        for split in ('test','ood'):
            lines += ['### '+split,'','| 方法 | 1s FDE | 2s ADE | 2s FDE | 2s RMSE | 2s FDE 95% CI | 覆盖率 |',
                      '| --- | ---: | ---: | ---: | ---: | --- | ---: |']
            for name,entry in table.items():
                score=entry['scores'][split]['0']
                flights=np.array([v['FDE_2s'] for v in score['per_flight'].values()])
                rng=np.random.default_rng(20261203)
                ci=np.quantile(flights[rng.integers(0,len(flights),(2000,len(flights)))].mean(1),[.025,.975])
                values=' | '.join(f'{score[k]:.4f}' for k in ('FDE_1s','ADE_2s','FDE_2s','RMSE_2s'))
                lines.append(f'| {name} | {values} | [{ci[0]:.4f}, {ci[1]:.4f}] | {score["coverage"]:.0%} |')
            lines+=['']
    lines+=['RLS为现有在线关联方法，3秒后开始积累更新、20次后启用，之前回退恒输入；只进入连续表。',
      'Dynamics-ZeroAlpha保持当前角速度，将未来等效角加速度设零，未知惯量时不称真实零力矩。',
      '原ROS IMM使用外部速度，不属于本次仅位姿协议；此处采用纯位置IMM-P。',
      '完整预测见predictions，逐机动统计见per_family.json；耗时是离线批量耗时，不是在线延迟。','']
    (output/'report.md').write_text('\n'.join(lines))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--data',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--duration',type=float,default=16.)
    parser.add_argument('--resume',action='store_true',help='Resume an interrupted run; verify hashes and completed exports')
    args=parser.parse_args()
    if args.output.exists() and not args.resume: parser.error('Output must be a new directory, or pass --resume')
    if args.resume and not (args.output/'protocol.json').exists(): parser.error('No protocol to resume')
    if not args.data.exists(): generate_complex(args.data,args.duration)
    manifest=json.loads((args.data/'manifest.json').read_text())
    if manifest['dt'] != .02: parser.error('Require 50 Hz data')
    args.output.mkdir(parents=True,exist_ok=args.resume); (args.output/'predictions').mkdir(exist_ok=args.resume)
    torch.set_num_threads(1)
    owners={}
    for name, meta in manifest['flights'].items():
        if owners.setdefault(meta['truth_sha256'],meta['split']) != meta['split']:
            raise ValueError('Shared ground truth across splits')
        path=args.data/meta['split']/(name+'.npz')
        if sha(path) != meta['sha256']: raise ValueError('Data hash mismatch')
    sets={s:Windows(args.data,s) for s in ('val','test','ood')}
    for split, ds in sets.items(): ds.paths=sorted((args.data/split).glob('*.npz'))
    protocol={'status':'running','data_manifest_sha256':sha(args.data/'manifest.json'),
      'history_seconds':3,'forecast_seconds':2,'raw_hz':50,'origin_stride_seconds':.2,
      'training_required':False,'selection':'validation flight-macro 1s FDE only',
      'data_sha256':{s:ds.hashes for s,ds in sets.items()},
      'source_sha256':{str(p.relative_to(ROOT)):sha(p) for p in
        [Path(__file__),Path(__file__).with_name('scenarios.py'),Path(__file__).with_name('experiment.py'),
         Path(__file__).with_name('methods.py'),ROOT/'scripts/benchmark_pose_replay.cpp',
         ROOT/'src/predictor/src/Pose-KF.cpp']+list((ROOT/'src/predictor/learning/uav_dynamics').glob('*.py'))},
      'continuous_note':'Dynamics variants keep all past observations; never mix with finite-history table'}
    if args.resume:
        previous=json.loads((args.output/'protocol.json').read_text())
        if previous['status']=='complete': parser.error('Run already complete')
        for key in ('data_manifest_sha256','data_sha256'):
            if previous[key]!=protocol[key]: raise ValueError('Resume data mismatch: '+key)
        for source,digest in previous['source_sha256'].items():
            if source != str(Path(__file__).relative_to(ROOT)) and protocol['source_sha256'][source]!=digest:
                raise ValueError('Resume algorithm changed: '+source)
        protocol['resumed_from_source_sha256']=previous['source_sha256']
        protocol['selected']=previous.get('selected',{})
        protocol['tuning']=previous.get('tuning',{})
    write_json(args.output/'protocol.json',protocol)
    binary=(args.output/'pose_replay').resolve()
    subprocess.run(['g++','-O2','-std=c++17','-I/usr/include/eigen3','-I'+str(ROOT/'src/predictor'),
      '-I'+str(ROOT/'src/predictor/include'),str(ROOT/'scripts/benchmark_pose_replay.cpp'),
      str(ROOT/'src/predictor/src/Pose-KF.cpp'),'-o',str(binary)],check=True)
    val=sets['val']; config=Config(history=31,horizon=20,dt=.1,hidden=48)
    tuning=protocol.get('tuning',{}); selected=protocol.get('selected',{})
    def choose(name, candidates, predict):
        if name in selected:
            print(f'Resume validation {name}: {selected[name]}',flush=True)
            return
        scores=[]
        for candidate in candidates:
            start=time.perf_counter(); value=metrics(predict(candidate),val)['FDE_1s']
            scores.append(value); print(f'validation {name} {candidate}: {value:.4f} ({time.perf_counter()-start:.1f}s)',flush=True)
        selected[name]=candidates[int(np.argmin(scores))]
        tuning[name]=[{'candidate':c,'FDE_1s':v} for c,v in zip(candidates,scores)]
    def fit(n):
        config.fit_points=n
        with torch.inference_mode(): return baselines(val.low,config)['CA'].numpy()
    choose('fit_points',[6,10,16],fit); config.fit_points=selected['fit_points']
    choose('IMM-P',[(q,s) for q in [.3,1.,3.] for s in [.95,.99]],
           lambda c:imm_predict(val.x,acceleration_noise=c[0],stay=c[1]))
    for name,mode in [('Pose-KF','pose'),('KF','kf')]:
        choose(name,[.0001,.001,.01],lambda q:pose_predict(val,binary,q,mode))
    choose('Dynamics-Const',[.2,.5,1.],lambda q:dynamics(val,q)['constant'])
    # Dynamics ablations deliberately share the selected EKF to isolate future inputs.
    protocol.update(selected=selected,tuning=tuning)
    write_json(args.output/'protocol.json',protocol)
    results={}; continuous={}; by_family={}
    for split in ('test','ood'):
        ds=sets[split]
        def existing(name,prefix=''):
            path=args.output/'predictions'/f'{prefix}{name}_0_{split}.csv.gz'
            if not args.resume or not path.exists(): return None
            try:
                with gzip.open(path,'rt') as stream: rows=list(csv.DictReader(stream))
                if len(rows)!=len(ds)*20: return None
                prediction=np.empty_like(ds.y,dtype=float)
                for j,row in enumerate(rows):
                    i,k=divmod(j,20)
                    assert row['flight_id']==ds.ids[i] and int(row['horizon_index'])==k+1
                    assert row['method_id']==prefix+name and row['status']=='ok'
                    assert abs(float(row['origin_t'])-ds.origins[i])<1e-8
                    assert int(row['noise_seed'])==ds.noise[i] and row['trajectory_id']==ds.groups[i]
                    assert abs(float(row['target_t'])-ds.origins[i]-(k+1)*.1)<1e-7
                    assert all(abs(float(row['truth_'+c])-ds.y[i,k,a])<1e-6 for a,c in enumerate('xyz'))
                    prediction[i,k]=[float(row['pred_'+c]) for c in 'xyz']
                metrics(prediction,ds)
            except (AssertionError,ValueError,EOFError,OSError):
                print('Incomplete export; recomputing '+str(path),flush=True)
                return None
            print('Verified existing '+str(path),flush=True)
            return prediction
        def save(name, prediction, elapsed, table=results, prefix=''):
            score=metrics(prediction,ds)
            entry=table.setdefault(name,{'scores':{},'batch_seconds':{}})
            entry['scores'][split]={'0':score}; entry['batch_seconds'][split+'_0']=elapsed
            if elapsed is not None:
                export(args.output/'predictions'/f'{prefix}{name}_0_{split}.csv.gz',prediction,ds,prefix+name,0)
            families={g:manifest['flights'][g+'_n0']['family'] for g in set(ds.groups)}
            by_family[f'{prefix}{name}/{split}']={family:{
                k:float(np.mean([v[k] for g,v in score['per_flight'].items() if families[g]==family]))
                for k in ('FDE_1s','ADE_2s','FDE_2s')}
                for family in sorted(set(families.values()))}
            print(f'{prefix}{name} {split}: FDE2s={score["FDE_2s"]:.4f}',flush=True)
            write_json(args.output/'results.partial.json',results)
        start=time.perf_counter()
        with torch.inference_mode(): preds=baselines(ds.low,config)
        for name in ('CV','CA'):
            cached=existing(name)
            save(name,preds[name].numpy() if cached is None else cached,time.perf_counter()-start if cached is None else None)
        start=time.perf_counter(); q,stay=selected['IMM-P']
        pred=existing('IMM-P'); cached=pred is not None
        if not cached: pred=imm_predict(ds.x,acceleration_noise=q,stay=stay)
        save('IMM-P',pred,None if cached else time.perf_counter()-start)
        for name,mode in [('Pose-KF','pose'),('KF','kf')]:
            start=time.perf_counter(); pred=existing(name); cached=pred is not None
            if not cached: pred=pose_predict(ds,binary,selected[name],mode)
            save(name,pred,None if cached else time.perf_counter()-start)
        preds={mode:existing(name) for mode,name in [('constant','Dynamics-Const'),('zero_torque','Dynamics-ZeroAlpha')]}
        elapsed=None
        if any(value is None for value in preds.values()):
            start=time.perf_counter(); preds=dynamics(ds,selected['Dynamics-Const']); elapsed=time.perf_counter()-start
        for mode,name in [('constant','Dynamics-Const'),('zero_torque','Dynamics-ZeroAlpha')]: save(name,preds[mode],elapsed)
        preds={mode:existing(name,'continuous_') for mode,name in [('constant','Dynamics-Const'),('zero_torque','Dynamics-ZeroAlpha'),('identified','Dynamics-RLS')]}
        elapsed=None
        if any(value is None for value in preds.values()):
            start=time.perf_counter(); preds=dynamics(ds,selected['Dynamics-Const'],True); elapsed=time.perf_counter()-start
        for mode,name in [('constant','Dynamics-Const'),('zero_torque','Dynamics-ZeroAlpha'),('identified','Dynamics-RLS')]:
            save(name,preds[mode],elapsed,continuous,'continuous_')
        write_json(args.output/'results.partial.json',results)
    write_json(args.output/'results.json',results)
    write_json(args.output/'continuous_results.json',continuous)
    write_json(args.output/'per_family.json',by_family)
    report(args.output,results,continuous,manifest)
    protocol['status']='complete'; write_json(args.output/'protocol.json',protocol)
    print('COMPLETE '+str(args.output),flush=True)

if __name__=='__main__': main()

"""Formal simulation baseline training and full-path, flight-macro evaluation.

Run from repository root with PYTHONPATH=src/predictor/learning.
The generated task is an independent forward dynamics simulation, not real flight.
"""
import argparse
import copy
import csv
import gzip
import hashlib
import json
import os
from pathlib import Path
import random
import subprocess
import sys
import time
from dataclasses import asdict

import numpy as np
import torch
from torch.utils.data import Dataset, DataLoader
from uav_hybrid.model import Config, Forecaster, baselines, objective
from uav_hybrid.experiment import matrix_quaternion
from uav_dynamics.geometry import exp
from uav_dynamics.estimator import Config as DynamicsConfig, DynamicsEstimator
from uav_limm.config import ModelConfig
from uav_limm.limm import LIMM
from .methods import VelocityGRU, imm_predict

ROOT=Path(__file__).resolve().parents[4]
METHODS={'GRU-P':'gru_position','GRU-Pose':'gru','Hybrid-Reference':'hybrid','Velocity-GRU':'velocity'}


def sha(path): return hashlib.sha256(Path(path).read_bytes()).hexdigest()
def write_json(path,value): Path(path).write_text(json.dumps(value,indent=2,allow_nan=False)+'\n')
def seed_all(seed):
    random.seed(seed); np.random.seed(seed); torch.manual_seed(seed)


def generate(root):
    root.mkdir(parents=True,exist_ok=False)
    manifest={'generator':'independent controlled specific-thrust/body-rate forward integration',
              'dt':.02,'duration':10.,'position_std':.15,'attitude_std':.05,
              'split_seed':20261202,'counts':{'train':24,'val':8,'test':20,'ood':20},
              'noise_seeds':{'train':[0],'val':[0],'test':[0,1,2],'ood':[0,1,2]},'flights':{}}
    for sidx,(split,count) in enumerate(manifest['counts'].items()):
        (root/split).mkdir()
        for flight in range(count):
            trajectory_seed=20261202+10000*sidx+flight
            rng=np.random.default_rng(trajectory_seed)
            t=np.arange(501)*.02
            freq=rng.uniform(.35,.8,3)*(1.7 if split=='ood' else 1.)
            phase=rng.uniform(-np.pi,np.pi,4)
            amp=rng.uniform(.04,.12,3); amp[2]*=2
            drag=float(rng.uniform(.02,.08) if split!='ood' else rng.uniform(.1,.2))
            wind=rng.uniform(-.3,.3,3)*(2 if split=='ood' else 1)
            p=rng.uniform([-2,-2,15],[2,2,20]); v=rng.uniform(-.5,.5,3)
            r=exp(rng.uniform(-.05,.05,3))
            positions=[]; rotations=[]
            # Body rates are exogenous smooth inputs, independent of velocity-heading.
            # Vertical thrust feedback cancels gravity; drag/wind remain unmodeled disturbances.
            for now in t:
                positions.append(p.copy()); rotations.append(r.copy())
                w=amp*freq*np.cos(freq*now+phase[:3])
                mid=r@exp(.01*w)
                thrust=9.8/max(mid[2,2],.5)+.35*np.sin(.6*now+phase[3])
                a=thrust*mid[:,2]-[0,0,9.8]-drag*(v-wind)
                p=p+.02*v+.5*.02**2*a; v=v+.02*a; r=r@exp(.02*w)
            positions=np.asarray(positions); rotations=np.asarray(rotations)
            trajectory_id=f'{split}_{flight:03d}'
            truth_hash=hashlib.sha256(np.ascontiguousarray(positions).tobytes()).hexdigest()
            for noise_seed in manifest['noise_seeds'][split]:
                nrng=np.random.default_rng(trajectory_seed*10+noise_seed)
                noisy=rotations@np.stack([exp(x) for x in nrng.normal(0,.05,(len(t),3))])
                pose=np.column_stack((positions+nrng.normal(0,.15,positions.shape),matrix_quaternion(noisy)))
                name=f'{trajectory_id}_n{noise_seed}'
                path=root/split/f'{name}.npz'
                np.savez_compressed(path,t=t,pose=pose,truth=positions)
                manifest['flights'][name]={'split':split,'trajectory_id':trajectory_id,
                    'trajectory_seed':trajectory_seed,'noise_seed':noise_seed,'truth_sha256':truth_hash,
                    'frequency':freq.tolist(),'amplitude':amp.tolist(),'phase':phase.tolist(),
                    'drag':drag,'wind':wind.tolist(),'sha256':sha(path)}
    write_json(root/'manifest.json',manifest)


class Windows(Dataset):
    def __init__(self,root,split):
        self.x=[]; self.y=[]; self.ids=[]; self.groups=[]; self.noise=[]; self.origins=[]
        self.hashes={}; self.flights=[]
        manifest=json.loads((root/'manifest.json').read_text())
        for path in sorted((root/split).glob('*.npz')):
            self.hashes[path.name]=sha(path)
            f=np.load(path); meta=manifest['flights'][path.stem]
            for origin in range(150,len(f['t'])-100,10):
                self.x.append(f['pose'][origin-150:origin+1])
                self.y.append(f['truth'][origin+5:origin+101:5])
                self.ids.append(path.stem); self.groups.append(meta['trajectory_id'])
                self.noise.append(meta['noise_seed']); self.origins.append(float(f['t'][origin]))
        self.x=np.asarray(self.x,dtype=np.float32); self.y=np.asarray(self.y,dtype=np.float32)
        self.low=torch.tensor(self.x[:,::5]); self.target=torch.tensor(self.y)
        if not len(self.x): raise ValueError('No complete benchmark windows')
    def __len__(self): return len(self.x)
    def __getitem__(self,i): return self.low[i],self.target[i]


class PositionWindows(Dataset):
    def __init__(self,ds):
        self.ds=ds
        self.x=ds.low[...,:3]-ds.low[:,:1,:3]
        self.y=ds.target-ds.low[:,:1,:3]
        # Training-only historical windows for normalization. No future labels.
        self.flights=[(None,x.numpy(),None) for x in self.x]
    def __len__(self): return len(self.ds)
    def __getitem__(self,i): return self.x[i],self.y[i]


def macro(values,groups):
    return float(np.mean([values[np.asarray(groups)==g].mean() for g in sorted(set(groups))]))


def metrics(pred,ds):
    if pred.shape!=ds.y.shape or not np.isfinite(pred).all():
        raise ValueError('Incomplete or nonfinite forecast: do not silently drop windows')
    de=np.linalg.norm(pred-ds.y,axis=-1)
    out={'windows':len(ds),'independent_flights':len(set(ds.groups)),'coverage':1.,'per_flight':{}}
    for g in sorted(set(ds.groups)):
        e=de[np.asarray(ds.groups)==g]
        values={}
        for n,k in [('0.5s',5),('1s',10),('2s',20)]:
            values.update({f'ADE_{n}':float(e[:,:k].mean()),f'FDE_{n}':float(e[:,k-1].mean()),
                           f'RMSE_{n}':float(np.sqrt((e[:,k-1]**2).mean()))})
        out['per_flight'][g]=values
    for key in next(iter(out['per_flight'].values())):
        # RMSE must take the root after macro averaging squared distances.
        v=np.array([x[key] for x in out['per_flight'].values()])
        out[key]=float(np.sqrt(np.mean(v*v)) if key.startswith('RMSE') else np.mean(v))
    out['step_DE']=[macro(de[:,k],ds.groups) for k in range(20)]
    return out


def pose_predict(ds,binary,q,mode='pose'):
    header=np.asarray([len(ds),151,20],dtype=np.int64).tobytes()
    result=subprocess.run([str(binary),str(q),mode],input=header+ds.x.astype(np.float64).tobytes(),capture_output=True,check=True)
    return np.frombuffer(result.stdout,dtype=np.float64).copy().reshape(len(ds),20,3)


def dynamics_predict(ds,thrust_rw):
    predictions=[]
    config=DynamicsConfig(warmup=2.999,thrust_rw=thrust_rw,inertia_ratio=None)
    for i,window in enumerate(ds.x):
        model=DynamicsEstimator(config)
        for j,pose in enumerate(window): model.update(j*.02,pose[:3],pose[3:])
        predictions.append(model.predict(.1,20,mode='constant')['position'])
        if (i+1)%200==0: print(f'Dynamics windows {i+1}/{len(ds)}',flush=True)
    return np.asarray(predictions)


@torch.inference_mode()
def predict_model(model,ds,limm=False):
    result=[]; model.eval()
    for h,_ in DataLoader(ds,batch_size=128):
        if limm:
            origin=h[:,:1,:3]; out=model(h[...,:3]-origin)['positions']+origin
        else: out=model(h)['position']
        result.append(out.cpu().numpy())
    return np.concatenate(result)


def train(ds,val,config,seed,name,out,epochs,limm_stage=None,model=None):
    seed_all(seed)
    is_limm=name=='LIMM-Adapted'
    if model is None:
        model=VelocityGRU(config) if name=='Velocity-GRU' else Forecaster(config,METHODS[name])
    trainset=PositionWindows(ds) if is_limm else ds
    if is_limm and limm_stage=='upstream': model.upstream.fit_scalers(trainset)
    parameters=[p for p in model.parameters() if p.requires_grad]
    optimizer=torch.optim.AdamW(parameters,lr=.001 if is_limm else .002,weight_decay=.001)
    loader=DataLoader(trainset,batch_size=128,shuffle=True,generator=torch.Generator().manual_seed(seed))
    best=float('inf'); best_epoch=0; best_state=None; records=[]; steps=0
    start=time.perf_counter()
    for epoch in range(1,epochs+1):
        model.train(); total=0
        for h,y in loader:
            optimizer.zero_grad(set_to_none=True)
            if is_limm:
                module=model.upstream if limm_stage=='upstream' else model
                loss=module.loss(h,y)
            else: loss=objective(model(h),y,.01 if name=='Hybrid-Reference' else 0,config.dt)
            if not torch.isfinite(loss): raise FloatingPointError(f'{name}: nonfinite loss')
            loss.backward(); torch.nn.utils.clip_grad_norm_(parameters,10,error_if_nonfinite=True)
            optimizer.step(); steps+=1
            if is_limm:
                for group in optimizer.param_groups: group['lr']=.001*.9**(steps//6000)
            total+=loss.item()*len(h)
        model.eval()
        with torch.inference_mode():
            if is_limm and limm_stage=='upstream':
                errs=[]
                for h,y in DataLoader(PositionWindows(val),batch_size=128):
                    curves=model.upstream(h)['positions']
                    errs.append((curves[:,9]-y[:,9,None]).norm(dim=-1).mean(-1).numpy())
                score=macro(np.concatenate(errs),val.groups)
            else:
                prediction=predict_model(model,val,is_limm)
                score=macro(np.linalg.norm(prediction[:,9]-val.y[:,9],axis=-1),val.groups)
        records.append({'epoch':epoch,'objective':total/len(trainset),'val_flight_macro_1s_FDE':score})
        if score<best:
            best=score; best_epoch=epoch; best_state=copy.deepcopy(model.state_dict())
        if epoch==1 or epoch%10==0: print(f'{name} seed={seed} {limm_stage or ""} epoch={epoch} val1s={score:.5f}',flush=True)
        if epoch-best_epoch>=20: break
    model.load_state_dict(best_state); model.eval()
    stem=f'{name}_{seed}'+(f'_{limm_stage}' if limm_stage else '')
    metadata={'name':name,'seed':seed,'stage':limm_stage,'config':asdict(config),
        'best_epoch':best_epoch,'completed_epochs':len(records),'max_epochs':epochs,'patience':20,
        'validation_selection':'flight macro 1s FDE; upstream: mean branch endpoint errors',
        'train_sha256':ds.hashes,'val_sha256':val.hashes,'records':records,
        'parameters':sum(p.numel() for p in model.parameters()),'seconds':time.perf_counter()-start}
    torch.save({'config':asdict(config),'name':name,'state_dict':model.state_dict(),'metadata':metadata},out/f'{stem}.pt')
    write_json(out/f'{stem}.json',metadata)
    return model


def export(path,pred,ds,name,seed):
    fields=['flight_id','trajectory_id','method_id','train_seed','noise_seed','origin_t','available_t',
            'target_t','horizon_index','pred_x','pred_y','pred_z','truth_x','truth_y','truth_z','status']
    with gzip.open(path,'wt',newline='') as f:
        writer=csv.writer(f); writer.writerow(fields)
        for i,curve in enumerate(pred):
            for k,p in enumerate(curve):
                writer.writerow([ds.ids[i],ds.groups[i],name,seed,ds.noise[i],ds.origins[i],'',
                    round(ds.origins[i]+(k+1)*.1,8),k+1,*map(float,p),*map(float,ds.y[i,k]),'ok'])


def summarize(out,results):
    lines=['# 统一 baseline 仿真评测（2026-12-02）','',
       '本表是独立前向动力学仿真的本项目协议结果，不是原论文数字或真实飞行外测。',
       '历史3 s（50 Hz 151帧，网络确定性下采样31帧），预测2 s/20点；起点间隔0.2 s。',
       '每种测试条件20条独立飞行、每条3个噪声版本；先飞行内平均，再等权平均独立飞行。',
       '学习模型3个训练种子11/22/33，均以验证集1 s FDE选择权重。数值单位m。',
       '标准差仅表示训练随机性；CI按独立飞行聚类。所有方法覆盖率单独核验为100%。','']
    for split in ['test','ood']:
        lines+=['## '+('同分布测试' if split=='test' else '频率/阻力/风扰动联合偏移测试'),'',
           '| 方法 | 0.5s FDE | 1s FDE | 2s ADE | 2s FDE | 2s终点RMSE | 2s FDE聚类95% CI |',
           '| --- | ---: | ---: | ---: | ---: | ---: | --- |']
        for name,entry in results.items():
            runs=list(entry['scores'][split].values())
            vals=[]
            for key in ['FDE_0.5s','FDE_1s','ADE_2s','FDE_2s','RMSE_2s']:
                v=np.array([r[key] for r in runs]); vals.append(f'{v.mean():.4f}'+(f' ± {v.std(ddof=1):.4f}' if len(v)>1 else ''))
            flights=sorted(runs[0]['per_flight'])
            fv=np.array([[r['per_flight'][g]['FDE_2s'] for g in flights] for r in runs]).mean(0)
            rng=np.random.default_rng(20261202)
            boot=fv[rng.integers(0,len(fv),(2000,len(fv)))].mean(1)
            lo,hi=np.quantile(boot,[.025,.975])
            lines.append('| '+name+' | '+' | '.join(vals)+f' | [{lo:.4f}, {hi:.4f}] |')
        lines+=['']
    lines+=['## 解释边界','',
       '- Hybrid-Reference 是已有原型重训，不能将其作为尚未定义的新方法。',
       '- Velocity-GRU 是 VECTOR 启发的速度表示适配，不宣称逐项复现作者架构。',
       '- LIMM-Adapted 保留三路 Transformer-LSTM 与学习式IMM；本协议更改时域和隐藏维度。',
       '- Pose-KF 调用仓库原有 C++ 算法；IMM-P 为新实现的纯位置CV/CA/水平CT多模型。',
       '- Dynamics-Const 使用未知惯量的位姿EKF；每个预测起点重新重放3秒历史。',
       '- 物理生成器含独立偏航及阻力/风扰动，但不等于旋翼气动或实机验证。',
       '- 表中预测器前端不同，不能把全部收益归因于网络结构。新方法须另做前端×预测器消融。',
       '- 这里只记录离线精度与批量耗时，未把批量推理时间当作在线延迟。','',
       '配置、版本、哈希和验证选参见 protocol.json；完整评分见 results.json；',
       '原始逐步预测及真值见 predictions/*.csv.gz，配对比较见 paired_comparisons.json。','']
    (out/'report.md').write_text('\n'.join(lines))


def paired(results,out):
    comparisons={}
    for split in ['test','ood']:
        comparisons[split]={}
        base=list(results['GRU-Pose']['scores'][split].values())
        groups=sorted(base[0]['per_flight'])
        ref=np.array([[r['per_flight'][g]['FDE_2s'] for g in groups] for r in base]).mean(0)
        for name,data in results.items():
            runs=list(data['scores'][split].values())
            value=np.array([[r['per_flight'][g]['FDE_2s'] for g in groups] for r in runs]).mean(0)
            diff=value-ref; rng=np.random.default_rng(20261202)
            boot=diff[rng.integers(0,len(diff),(2000,len(diff)))].mean(1)
            comparisons[split][name]={'delta_FDE_2s_vs_GRU_Pose':float(diff.mean()),
                'paired_flight_bootstrap_95CI':np.quantile(boot,[.025,.975]).tolist()}
    write_json(out/'paired_comparisons.json',comparisons)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--data',type=Path,required=True); p.add_argument('--output',type=Path,required=True)
    p.add_argument('--epochs',type=int,default=200)
    args=p.parse_args()
    if args.epochs<1: p.error('epochs must be positive')
    torch.set_num_threads(1); torch.use_deterministic_algorithms(True)
    if not args.data.exists(): generate(args.data)
    args.output.mkdir(parents=True,exist_ok=False); (args.output/'predictions').mkdir()
    sets={s:Windows(args.data,s) for s in ['train','val','test','ood']}
    # Trajectory IDs and truth hashes must remain isolated across split boundaries.
    manifest=json.loads((args.data/'manifest.json').read_text()); owners={}
    for meta in manifest['flights'].values():
        previous=owners.setdefault(meta['truth_sha256'],meta['split'])
        if previous!=meta['split']: raise ValueError('Shared truth across splits')
    sources=[Path(__file__),Path(__file__).with_name('methods.py'),ROOT/'scripts/benchmark_pose_replay.cpp']
    sources+=list((ROOT/'src/predictor/learning/uav_hybrid').glob('*.py'))
    sources+=list((ROOT/'src/predictor/learning/uav_limm').glob('*.py'))
    sources+=list((ROOT/'src/predictor/learning/uav_dynamics').glob('*.py'))
    protocol={'status':'running','max_epochs':args.epochs,'train_seeds':[11,22,33],
      'selection':'validation flight macro 1s FDE; no test-based method selection',
      'optimizer':'AdamW lr=.002 (LIMM .001), weight_decay .001, batch128, clip10, patience20',
      'data_manifest_sha256':sha(args.data/'manifest.json'),'data_sha256':{s:d.hashes for s,d in sets.items()},
      'source_sha256':{str(f.relative_to(ROOT)):sha(f) for f in sources},
      'versions':{'python':sys.version,'torch':str(torch.__version__),'numpy':np.__version__},
      'history_seconds':3,'raw_hz':50,'network_hz':10,'forecast_seconds':2,'origin_stride_seconds':.2,
      'windows':{s:len(d) for s,d in sets.items()},'deviations_from_broad_protocol':[
        'This run completes the independent forward-dynamics simulation tier only; no real-flight data.',
        'One fixed learning configuration per architecture; validation tunes classical parameters only.',
        'LIMM hidden32/FF128/layers3/heads4; adaptation rather than paper table reproduction.',
        'Proposed new differentiation-plus-physics model is not yet frozen; Hybrid is an internal reference.',
        'No neural differentiation training or continuous deployment table in this prediction-baseline run.']}
    write_json(args.output/'protocol.json',protocol)
    binary=(args.output/'pose_replay').resolve()
    subprocess.run(['g++','-O2','-std=c++17','-I/usr/include/eigen3','-I'+str(ROOT/'src/predictor'),
        '-I'+str(ROOT/'src/predictor/include'),str(ROOT/'scripts/benchmark_pose_replay.cpp'),
        str(ROOT/'src/predictor/src/Pose-KF.cpp'),'-o',str(binary)],check=True)
    config=Config(history=31,horizon=20,dt=.1,hidden=48)
    val=sets['val']; tuning={}
    best=(float('inf'),None)
    for n in [6,10,16]:
        config.fit_points=n
        with torch.inference_mode(): pred=baselines(val.low,config)['CA'].numpy()
        score=metrics(pred,val)['FDE_1s']; tuning[f'fit_{n}']=score
        if score<best[0]: best=(score,n)
    config.fit_points=best[1]
    classical={
      'IMM-P':[(q,stay) for q in [.3,1.,3.] for stay in [.95,.99]],
      'Pose-KF':[.0001,.001,.01], 'Dynamics-Const':[.2,.5,1.]}
    selected={}
    for name,candidates in classical.items():
        best=(float('inf'),None)
        for candidate in candidates:
            if name=='IMM-P': pred=imm_predict(val.x,acceleration_noise=candidate[0],stay=candidate[1])
            elif name=='Pose-KF': pred=pose_predict(val,binary,candidate)
            else: pred=dynamics_predict(val,candidate)
            score=metrics(pred,val)['FDE_1s']; tuning[f'{name}_{candidate}']=score
            print(f'validation {name} {candidate}: {score:.5f}',flush=True)
            if score<best[0]: best=(score,candidate)
        selected[name]=best[1]
    protocol.update(config=asdict(config),selected=selected,tuning=tuning)
    write_json(args.output/'protocol.json',protocol)
    results={}
    def record(name,seed,model=None):
        entry=results.setdefault(name,{'scores':{'test':{},'ood':{}},'batch_seconds':{}})
        for split in ['test','ood']:
            ds=sets[split]; start=time.perf_counter()
            if model is not None: pred=predict_model(model,ds,name=='LIMM-Adapted')
            elif name in ['CV','CA']:
                with torch.inference_mode(): pred=baselines(ds.low,config)[name].numpy()
            elif name=='IMM-P': pred=imm_predict(ds.x,acceleration_noise=selected[name][0],stay=selected[name][1])
            elif name=='Pose-KF': pred=pose_predict(ds,binary,selected[name])
            else: pred=dynamics_predict(ds,selected[name])
            entry['batch_seconds'][f'{split}_{seed}']=time.perf_counter()-start
            entry['scores'][split][str(seed)]=metrics(pred,ds)
            export(args.output/'predictions'/f'{name}_{seed}_{split}.csv.gz',pred,ds,name,seed)
            print(f'{name} seed={seed} split={split} FDE2s={entry["scores"][split][str(seed)]["FDE_2s"]:.5f}',flush=True)
        write_json(args.output/'results.partial.json',results)
    for name in ['CV','CA','IMM-P','Pose-KF','Dynamics-Const']: record(name,0)
    for seed in [11,22,33]:
        for name in METHODS:
            model=train(sets['train'],val,config,seed,name,args.output,args.epochs)
            record(name,seed,model)
        lc=ModelConfig(observation=31,horizon=20,dt=.1,hidden=32,heads=4,layers=3,feedforward=128)
        seed_all(seed); model=LIMM(lc)
        model=train(sets['train'],val,lc,seed,'LIMM-Adapted',args.output,args.epochs,'upstream',model)
        model.freeze_upstream()
        model=train(sets['train'],val,lc,seed,'LIMM-Adapted',args.output,args.epochs,'fusion',model)
        record('LIMM-Adapted',seed,model)
    write_json(args.output/'results.json',results); paired(results,args.output); summarize(args.output,results)
    protocol.update(status='complete',artifacts_sha256={p.name:sha(p) for p in args.output.glob('*.pt')})
    write_json(args.output/'protocol.json',protocol)
    print('COMPLETE '+str(args.output),flush=True)

if __name__=='__main__': main()

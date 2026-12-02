#!/usr/bin/env python3
"""Snapshot provenance or independently audit every exported prediction and checkpoint."""
import argparse
import csv
import gzip
import hashlib
import json
from pathlib import Path
import shutil
import subprocess

import numpy as np
import torch
from uav_benchmark.experiment import Windows
from uav_benchmark.inference import load

ROOT=Path(__file__).resolve().parents[1]
def sha(path): return hashlib.sha256(path.read_bytes()).hexdigest()
p=argparse.ArgumentParser(); p.add_argument('--run',type=Path,required=True)
p.add_argument('--data',type=Path,required=True); p.add_argument('--snapshot',action='store_true')
a=p.parse_args()
if a.snapshot:
    protocol=json.loads((a.run/'protocol.json').read_text())
    files=[ROOT/x for x in protocol['source_sha256']]
    files += [ROOT/'src/predictor/src/Pose-KF.cpp',ROOT/'src/predictor/include/predictor/Pose-KF.hpp',
              ROOT/'src/predictor/core/predictor.hpp',ROOT/'src/predictor/core/diagnostics.hpp',
              ROOT/'src/predictor/learning/uav_benchmark/inference.py',Path(__file__).resolve()]
    records={}
    for file in files:
        rel=file.relative_to(ROOT); expected=protocol['source_sha256'].get(str(rel))
        if expected and sha(file)!=expected: raise ValueError(f'Changed training source: {rel}')
        dest=a.run/'source_snapshot'/rel; dest.parent.mkdir(parents=True,exist_ok=True)
        shutil.copyfile(file,dest); records[str(rel)]=sha(dest)
    context={'source_sha256':records,
        'g++':subprocess.check_output(['g++','--version'],text=True).splitlines()[0],
        'git_head':subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),
        'working_tree_dirty':bool(subprocess.check_output(['git','status','--porcelain'],text=True)),
        'command':'PYTHONPATH=src/predictor/learning OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 .venv-limm/bin/python -u -m uav_benchmark.experiment --data '+str(a.data)+' --output '+str(a.run)+' --epochs 200'}
    (a.run/'source_snapshot.json').write_text(json.dumps(context,indent=2)+'\n')
    print('Training sources verified and snapshotted:',len(records)); raise SystemExit

protocol=json.loads((a.run/'protocol.json').read_text())
if protocol['status']!='complete': raise ValueError('Run not complete')
results=json.loads((a.run/'results.json').read_text())
for split,files in protocol['data_sha256'].items():
    for file,expected in files.items():
        if sha(a.data/split/file)!=expected: raise ValueError('Data hash changed')
for file,expected in protocol['artifacts_sha256'].items():
    if sha(a.run/file)!=expected: raise ValueError('Weight hash changed')
sets={s:Windows(a.data,s) for s in ['test','ood']}
checks=[]; reload_checks=[]
torch.set_num_threads(1)
for name,entry in results.items():
    for split,runs in entry['scores'].items():
        ds=sets[split]
        origin_indices={(ds.ids[i],round(ds.origins[i],8)):i for i in range(len(ds))}
        expected_keys={(ds.ids[i],round(ds.origins[i],8),k+1) for i in range(len(ds)) for k in range(20)}
        for seed,scores in runs.items():
            path=a.run/'predictions'/f'{name}_{seed}_{split}.csv.gz'
            seen=set(); grouped={}; first=[]
            with gzip.open(path,'rt') as f:
                for row in csv.DictReader(f):
                    origin=float(row['origin_t']); k=int(row['horizon_index']); fid=row['flight_id']
                    key=(fid,round(origin,8),k)
                    if key in seen or key not in expected_keys: raise ValueError('Duplicate/unexpected prediction')
                    seen.add(key)
                    if row['status']!='ok' or row['available_t']!='': raise ValueError('Invalid offline status')
                    if row['method_id']!=name or row['train_seed']!=seed: raise ValueError('Wrong method/seed')
                    if abs(float(row['target_t'])-origin-k*.1)>1e-7: raise ValueError('Wrong target time')
                    pred=np.array([float(row['pred_'+d]) for d in 'xyz'])
                    truth=np.array([float(row['truth_'+d]) for d in 'xyz'])
                    if not np.isfinite(np.r_[pred,truth]).all(): raise ValueError('Nonfinite record')
                    i=origin_indices[(fid,round(origin,8))]
                    if row['trajectory_id']!=ds.groups[i] or int(row['noise_seed'])!=ds.noise[i]:
                        raise ValueError('Wrong flight grouping/noise identifier')
                    if not np.array_equal(truth,ds.y[i,k-1].astype(float)):
                        raise ValueError('Exported truth differs from the shared dataset')
                    error=float(np.linalg.norm(pred-truth))
                    grouped.setdefault(row['trajectory_id'],[]).append((k,error))
                    if len(first)<20: first.append(pred)
            if seen!=expected_keys: raise ValueError('Missing predictions')
            per_group={}
            for group,records in grouped.items():
                records=np.array(records); vals={}
                for label,k in [('0.5s',5),('1s',10),('2s',20)]:
                    end=records[records[:,0]==k,1]
                    vals['FDE_'+label]=end.mean(); vals['RMSE_'+label]=np.sqrt((end*end).mean())
                    vals['ADE_'+label]=records[records[:,0]<=k,1].mean()
                per_group[group]=vals
            max_delta=0.
            for metric in next(iter(per_group.values())):
                vals=np.array([v[metric] for v in per_group.values()])
                computed=np.sqrt((vals*vals).mean()) if metric.startswith('RMSE') else vals.mean()
                max_delta=max(max_delta,abs(computed-scores[metric]))
                for group in per_group:
                    if abs(per_group[group][metric]-scores['per_flight'][group][metric])>2e-6:
                        raise ValueError('Per-flight score mismatch')
            if max_delta>2e-6: raise ValueError('Aggregate score mismatch')
            checks.append({'file':str(path.relative_to(a.run)),'rows':len(seen),'max_metric_delta':max_delta})
            if split=='test' and seed!='0':
                suffix='_fusion' if name=='LIMM-Adapted' else ''
                weight=a.run/f'{name}_{seed}{suffix}.pt'
                model=load(weight)
                with torch.inference_mode(): restored=model(ds.low[:1]).numpy()[0]
                delta=float(np.max(np.abs(restored-np.array(first))))
                if delta>5e-5: raise ValueError(f'Checkpoint reload disagreement: {name} {delta}')
                reload_checks.append({'weight':weight.name,'max_position_delta':delta})
report={'status':'passed','prediction_files':len(checks),'prediction_rows':sum(c['rows'] for c in checks),
    'complete_origin_horizon_coverage':True,'data_and_weights_sha256_verified':True,
    'export_metric_recalculation':checks,'checkpoint_reload_checks':reload_checks}
(a.run/'audit.json').write_text(json.dumps(report,indent=2)+'\n')
print(json.dumps({k:v for k,v in report.items() if not isinstance(v,list)},indent=2))

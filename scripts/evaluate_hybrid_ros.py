#!/usr/bin/env python3
"""Evaluate trained model seeds on the same ROS CSV and audit live/offline parity.

Run with PYTHONPATH=learning and the learning virtual environment.
"""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
import torch
from uav_hybrid.data import Flights, POSE_COLUMNS
from uav_hybrid.experiment import evaluate
from uav_hybrid.model import load_model
from uav_hybrid.runtime import StreamingPredictor


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--samples',type=Path,required=True)
    parser.add_argument('--run',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--seeds',type=int,nargs='+',default=[11,22,33])
    parser.add_argument('--online',type=Path)
    parser.add_argument('--observations',type=Path)
    args = parser.parse_args()
    if bool(args.online) != bool(args.observations):
        parser.error('--online and --observations must be provided together')
    if args.output.exists(): raise FileExistsError(args.output)
    torch.set_num_threads(1)
    model = load_model(args.run/f'Hybrid_{args.seeds[0]}.pt')
    dataset = Flights(args.samples,model.config)
    results = {'data_sha256':dataset.hashes,'windows':len(dataset),'runs':{},'checkpoint_sha256':{}}
    names = ['GRU','GRUPosition','Hybrid','HybridNoReg']
    for name in names:
        for seed in args.seeds:
            checkpoint = args.run/f'{name}_{seed}.pt'
            model = load_model(checkpoint)
            results['runs'][f'{name}_{seed}'] = evaluate(model,dataset,model.config)
            results['checkpoint_sha256'][checkpoint.name] = hashlib.sha256(checkpoint.read_bytes()).hexdigest()
    summary = {}
    for name in ['CV','CA','PoseGravity','PoseThrust']:
        first = next(iter(results['runs'].values()))[name]
        summary[name] = {m:{'mean':first[m],'std':0.} for m in ['ADE','FDE']}
    for name in names:
        summary[name] = {}
        for metric in ['ADE','FDE']:
            values = [results['runs'][f'{name}_{seed}']['model'][metric] for seed in args.seeds]
            summary[name][metric] = {'mean':float(np.mean(values)),
                                     'std':float(np.std(values,ddof=1)) if len(values)>1 else 0.}
    results['summary'] = summary
    if args.online:
        observed = np.genfromtxt(args.observations,delimiter=',',names=True,ndmin=1)
        live = np.genfromtxt(args.online,delimiter=',',names=True,ndmin=1)
        # Use original DDS input messages, including unsampled high-rate poses.
        runtime = StreamingPredictor.from_checkpoint(args.run/f'Hybrid_{args.seeds[0]}.pt')
        replay = {}
        for row in observed:
            pose = [float(row[column]) for column in POSE_COLUMNS]
            stamp = float(row['t'])
            if runtime.update(stamp,pose[:3],pose[3:]) and runtime.ready:
                replay[stamp] = runtime.predict()
        count = runtime.model.config.horizon
        errors = []
        if len(live)%count: raise ValueError('Incomplete emitted trajectory')
        for i in range(0,len(live),count):
            block = live[i:i+count]
            if not np.all(block['origin_stamp']==block['origin_stamp'][0]):
                raise ValueError('Mixed origins in emitted trajectory')
            expected = replay[float(block['origin_stamp'][0])]
            actual = np.column_stack([block['pred_'+axis] for axis in ['x','y','z']])
            if not np.isfinite(actual).all() or not np.isfinite(expected).all():
                raise ValueError('Nonfinite live/replayed prediction')
            np.testing.assert_allclose(actual,expected,atol=1e-5,rtol=1e-6)
            errors.append(float(np.max(np.abs(actual-expected))))
        if not errors: raise ValueError('No online predictions')
        results['live'] = {'observations':len(observed),'paths':len(errors),'steps':count,
                           'max_offline_difference_m':max(errors),'parity_passed':True,
                           'observation_sha256':hashlib.sha256(args.observations.read_bytes()).hexdigest(),
                           'prediction_sha256':hashlib.sha256(args.online.read_bytes()).hexdigest()}
    with args.output.open('x') as stream: json.dump(results,stream,indent=2)
    print(json.dumps({'summary':summary,'live':results.get('live')},indent=2))


if __name__ == '__main__':
    main()

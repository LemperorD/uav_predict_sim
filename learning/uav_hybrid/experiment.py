"""Reproducible method-level experiment; no claim to reproduce paper tables."""
import argparse
import copy
import json
import random
import time
from dataclasses import asdict
from pathlib import Path

import numpy as np
import torch
from torch.utils.data import DataLoader

from .data import Flights, POSE_COLUMNS, TRUTH_COLUMNS
from .model import Config, Forecaster, baselines, load_model, objective, save_model


def matrix_quaternion(r):
    """Stable wxyz conversion including rotations of pi; largest diagonal branch."""
    r00,r11,r22 = r[:,0,0],r[:,1,1],r[:,2,2]
    squares = np.maximum(np.stack((1+r00+r11+r22,1+r00-r11-r22,
                                    1-r00+r11-r22,1-r00-r11+r22),axis=-1),0)
    candidates = np.stack((
        np.stack((squares[:,0],r[:,2,1]-r[:,1,2],r[:,0,2]-r[:,2,0],r[:,1,0]-r[:,0,1]),-1),
        np.stack((r[:,2,1]-r[:,1,2],squares[:,1],r[:,1,0]+r[:,0,1],r[:,0,2]+r[:,2,0]),-1),
        np.stack((r[:,0,2]-r[:,2,0],r[:,1,0]+r[:,0,1],squares[:,2],r[:,2,1]+r[:,1,2]),-1),
        np.stack((r[:,1,0]-r[:,0,1],r[:,2,0]+r[:,0,2],r[:,2,1]+r[:,1,2],squares[:,3]),-1)),axis=1)
    selected = np.argmax(squares,axis=1)
    q = candidates[np.arange(len(r)),selected]/(2*np.sqrt(squares[np.arange(len(r)),selected,None]))
    return q/np.linalg.norm(q,axis=1,keepdims=True)


def generate(output, config, seed=2026, position_std=.15, attitude_std=.05):
    """Same analytic trajectory families and attitude construction as fake_drone.

    Independent amplitudes/phases/frequencies per flight, no shared flight windows.
    This is a kinematic simulator surrogate, not an aerodynamic simulator.
    """
    output.mkdir(parents=True, exist_ok=False)
    rng = np.random.default_rng(seed)
    manifest = {'seed': seed, 'config': asdict(config), 'position_std': position_std,
                'attitude_rotation_vector_std': attitude_std, 'yaw_rule': 'atan2(vy,vx)', 'flights': {}}
    for split, count in [('train', 24), ('val', 8), ('test', 8), ('ood', 8)]:
        folder = output/split; folder.mkdir()
        for index in range(count):
            kind = ['hover', 'straight', 'circle', 'helix', 'figure8', 'sinusoid', 'vertical', 'figure8'][index % 8]
            t = np.arange(301)*config.dt
            p = np.zeros((len(t),3)); p[:, 2] = 3
            a = np.zeros_like(p)
            v = np.zeros_like(p)
            freq = rng.uniform(.2, .55) if split != 'ood' else rng.uniform(.65, .9)
            amp = rng.uniform([1., 1., .3], [4., 3., 1.])
            phase = rng.uniform(-np.pi, np.pi, 3)
            if kind == 'straight':
                v[:] = rng.uniform(-1, 1, 3)
                p += t[:, None]*v
            elif kind in ('circle', 'helix'):
                p[:, 0] += amp[0]*np.cos(freq*t+phase[0])
                p[:, 1] += amp[0]*np.sin(freq*t+phase[0])
                v[:, 0] = -amp[0]*freq*np.sin(freq*t+phase[0])
                v[:, 1] = amp[0]*freq*np.cos(freq*t+phase[0])
                a[:, 0] = -amp[0]*freq**2*np.cos(freq*t+phase[0])
                a[:, 1] = -amp[0]*freq**2*np.sin(freq*t+phase[0])
                if kind == 'helix':
                    v[:, 2] = rng.uniform(-.2,.2)
                    p[:, 2] += v[:, 2]*t
            elif kind in ('figure8', 'sinusoid', 'vertical'):
                frequencies = [freq, 2*freq, .5] if kind == 'figure8' else rng.uniform(.2,.9,3)
                if kind == 'vertical': frequencies = [0, 0, freq]
                for k, w in enumerate(frequencies):
                    p[:, k] += amp[k]*np.sin(w*t+phase[k])
                    v[:, k] = amp[k]*w*np.cos(w*t+phase[k])
                    a[:, k] = -amp[k]*w*w*np.sin(w*t+phase[k])
            alpha = a + [0,0,config.gravity]
            # Match kinematic_source.cpp: yaw = atan2(vy,vx), not fixed yaw.
            yaw = np.arctan2(v[:, 1],v[:, 0])
            yc = np.column_stack((-np.sin(yaw),np.cos(yaw),np.zeros(len(t))))
            xb = np.cross(yc, alpha)
            xb /= np.linalg.norm(xb,axis=1,keepdims=True)
            yb = np.cross(alpha,xb); yb /= np.linalg.norm(yb,axis=1,keepdims=True)
            rotation = np.stack((xb,yb,np.cross(xb,yb)),axis=2)
            quat = matrix_quaternion(rotation)
            from .model import quaternion_matrix, so3_exp
            noisy_rotation = quaternion_matrix(torch.tensor(quat)) @ so3_exp(torch.tensor(rng.normal(0,attitude_std,(len(t),3))))
            mq = matrix_quaternion(noisy_rotation.numpy())
            mp = p + rng.normal(0,position_std,p.shape)
            name = f'{index:02d}_{kind}'
            np.savetxt(folder/(name+'.csv'), np.column_stack((t,mp,mq,p)), delimiter=',',
                       header=','.join(['t']+POSE_COLUMNS+TRUTH_COLUMNS), comments='', fmt='%.10g')
            manifest['flights'][f'{split}/{name}'] = {'kind':kind,'frequency':float(freq),
                                                      'amplitude':amp.tolist(),'phase':phase.tolist()}
    (output/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')


def evaluate(model, dataset, config):
    predictions, targets, baseline = [], [], {}
    start = time.perf_counter()
    with torch.no_grad():
        for history, target in DataLoader(dataset,batch_size=256):
            predictions.append(model(history)['position'])
            targets.append(target)
            for name, value in baselines(history,config).items():
                baseline.setdefault(name,[]).append(value)
    elapsed = time.perf_counter()-start
    methods = {name:torch.cat(values) for name,values in baseline.items()}
    methods['model'] = torch.cat(predictions)
    truth = torch.cat(targets)
    result = {}
    for name, prediction in methods.items():
        de = (prediction-truth).norm(dim=-1).numpy()
        per_flight = {}
        for flight in sorted(set(dataset.flight_ids)):
            subset = de[np.asarray(dataset.flight_ids)==flight]
            per_flight[flight] = {'ADE':float(subset.mean()),'FDE':float(subset[:,-1].mean()),'windows':len(subset)}
        result[name] = {'ADE':float(de.mean()), 'FDE':float(de[:,-1].mean()),
                        'step_DE':de.mean(0).tolist(), 'per_flight':per_flight,
                        'flight_mean_ADE':float(np.mean([r['ADE'] for r in per_flight.values()])),
                        'flight_mean_FDE':float(np.mean([r['FDE'] for r in per_flight.values()]))}
    result['windows'] = len(dataset)
    result['batch_evaluation_seconds'] = elapsed
    return result


def train_one(train, val, config, seed, kind, regularization, epochs, output):
    random.seed(seed); np.random.seed(seed); torch.manual_seed(seed)
    model = Forecaster(config,kind)
    optimizer = torch.optim.AdamW(model.parameters(),lr=.002,weight_decay=.001)
    loader = DataLoader(train,batch_size=128,shuffle=True,generator=torch.Generator().manual_seed(seed))
    best, best_epoch, state, log = float('inf'), 0, None, []
    for epoch in range(epochs):
        model.train(); total = 0.
        for history, target in loader:
            optimizer.zero_grad()
            loss = objective(model(history),target,regularization,config.dt)
            loss.backward(); torch.nn.utils.clip_grad_norm_(model.parameters(),5)
            optimizer.step(); total += loss.item()*len(history)
        model.eval()
        with torch.no_grad():
            error, count = 0., 0
            for history, target in DataLoader(val,batch_size=256):
                error += (model(history)['position']-target).square().sum().item()
                count += target.numel()
        score = error/count
        log.append({'epoch':epoch+1,'train_objective':total/len(train),'val_mse':score})
        if score < best:
            best, best_epoch, state = score, epoch+1, copy.deepcopy(model.state_dict())
        if (epoch+1)%10==0 or epoch==0:
            print(f'{output.stem} epoch={epoch+1} train={total/len(train):.5f} val={score:.5f}',flush=True)
        if epoch+1-best_epoch >= 15:
            break
    model.load_state_dict(state); model.eval()
    metadata = {'seed':seed,'regularization':regularization,'epochs':epochs,'best_epoch':best_epoch,
                'training_sha256':train.hashes,'validation_sha256':val.hashes,'log':log,
                'completed_epochs':len(log),'patience':15,'torch_version':str(torch.__version__),'numpy_version':np.__version__}
    save_model(output,model,metadata)
    return model, metadata


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('command',choices=['generate','run','evaluate'])
    parser.add_argument('--data',type=Path,required=True)
    parser.add_argument('--output',type=Path)
    parser.add_argument('--checkpoint',type=Path)
    parser.add_argument('--position-std',type=float,default=.15)
    parser.add_argument('--attitude-std',type=float,default=.05)
    parser.add_argument('--epochs',type=int,default=120)
    parser.add_argument('--seeds',type=int,nargs='+',default=[11,22,33])
    args = parser.parse_args()
    torch.set_num_threads(1); torch.use_deterministic_algorithms(True)
    config = Config()
    if args.command == 'generate':
        if not np.isfinite([args.position_std,args.attitude_std]).all() or min(args.position_std,args.attitude_std)<0:
            parser.error('Noise standard deviations must be finite and nonnegative')
        generate(args.data,config,position_std=args.position_std,attitude_std=args.attitude_std); return
    if args.output is None:
        parser.error('--output is required')
    if args.command == 'evaluate':
        if args.checkpoint is None: parser.error('--checkpoint is required')
        model = load_model(args.checkpoint)
        result = evaluate(model,Flights(args.data,model.config),model.config)
        with args.output.open('x') as stream: json.dump(result,stream,indent=2)
        return
    if args.epochs < 1: parser.error('--epochs must be positive')
    args.output.mkdir(parents=True,exist_ok=False)
    datasets = {split:Flights(args.data/split,config) for split in ['train','val','test','ood']}
    # Reject duplicated content across splits, in addition to split-by-flight generation.
    seen = set()
    for dataset in datasets.values():
        overlap = seen.intersection(dataset.hashes.values())
        if overlap: raise ValueError('Duplicate flight contents across splits')
        seen.update(dataset.hashes.values())
    results = {'config':asdict(config),'epochs':args.epochs,'seeds':args.seeds,
               'data_sha256':{s:d.hashes for s,d in datasets.items()},'runs':{}}
    for seed in args.seeds:
        for name, kind, reg in [('GRU','gru',0),('GRUPosition','gru_position',0),('Hybrid','hybrid',.01),('HybridNoReg','hybrid',0)]:
            path = args.output/f'{name}_{seed}.pt'
            model, metadata = train_one(datasets['train'],datasets['val'],config,seed,kind,reg,args.epochs,path)
            scores = {split:evaluate(model,datasets[split],config) for split in ['test','ood']}
            scores['best_epoch'] = metadata['best_epoch']
            results['runs'][f'{name}_{seed}'] = scores
            # Save after each run; all models selected exclusively by validation MSE.
            (args.output/'results.json').write_text(json.dumps(results,indent=2)+'\n')
            print(name,seed,{s:{k:round(scores[s]['model'][k],4) for k in ['ADE','FDE']} for s in ['test','ood']},flush=True)
    summary = {}
    for split in ['test','ood']:
        summary[split] = {}
        first = next(iter(results['runs'].values()))[split]
        for name in ['CV','CA','PoseGravity','PoseThrust']:
            summary[split][name] = {k:{'mean':first[name][k],'std':0.} for k in ['ADE','FDE']}
        for name in ['GRU','GRUPosition','Hybrid','HybridNoReg']:
            summary[split][name] = {}
            for key in ['ADE','FDE']:
                values = [results['runs'][f'{name}_{s}'][split]['model'][key] for s in args.seeds]
                summary[split][name][key] = {'mean':float(np.mean(values)),
                                           'std':float(np.std(values,ddof=1)) if len(values)>1 else 0.}
    results['summary'] = summary
    (args.output/'results.json').write_text(json.dumps(results,indent=2)+'\n')
    print(json.dumps(summary,indent=2))


if __name__ == '__main__':
    main()

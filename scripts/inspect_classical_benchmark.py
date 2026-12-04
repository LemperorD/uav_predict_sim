#!/usr/bin/env python3
"""Independently audit classical prediction exports and plot complex trajectories."""
import argparse
import csv
import gzip
import json
from pathlib import Path
import numpy as np
from uav_benchmark.experiment import ROOT, Windows, metrics, sha, write_json

p=argparse.ArgumentParser(description=__doc__)
p.add_argument('--run',type=Path,required=True); p.add_argument('--data',type=Path,required=True)
p.add_argument('--plot-python',default='/usr/bin/python3')
a=p.parse_args()
protocol=json.loads((a.run/'protocol.json').read_text())
assert protocol['status']=='complete'
assert sha(a.data/'manifest.json')==protocol['data_manifest_sha256']
for source, digest in protocol['source_sha256'].items():
    assert sha(ROOT/source)==digest, 'Source changed since run: '+source
checks={}
for filename,prefix in [('results.json',''),('continuous_results.json','continuous_')]:
    results=json.loads((a.run/filename).read_text())
    for split in ('test','ood'):
        ds=Windows(a.data,split)
        for file,digest in ds.hashes.items(): assert protocol['data_sha256'][split][file]==digest
        index={(flight,round(t,8)):i for i,(flight,t) in enumerate(zip(ds.ids,ds.origins))}
        assert len(index)==len(ds)
        for name,entry in results.items():
            prediction=np.full(ds.y.shape,np.nan); truth=np.full(ds.y.shape,np.nan); seen=set()
            path=a.run/'predictions'/f'{prefix}{name}_0_{split}.csv.gz'
            with gzip.open(path,'rt') as stream:
                for row in csv.DictReader(stream):
                    i=index[(row['flight_id'],round(float(row['origin_t']),8))]
                    k=int(row['horizon_index'])-1
                    assert 0<=k<20 and (i,k) not in seen
                    seen.add((i,k))
                    assert row['status']=='ok' and row['available_t']==''
                    assert row['trajectory_id']==ds.groups[i] and int(row['noise_seed'])==ds.noise[i]
                    assert row['method_id']==prefix+name and int(row['train_seed'])==0
                    assert abs(float(row['target_t'])-ds.origins[i]-(k+1)*.1)<1e-7
                    truth[i,k]=[float(row['truth_'+c]) for c in 'xyz']
                    prediction[i,k]=[float(row['pred_'+c]) for c in 'xyz']
            assert len(seen)==len(ds)*20
            np.testing.assert_allclose(truth,ds.y,rtol=0,atol=1e-6)
            score=metrics(prediction,ds)
            for key in ('FDE_0.5s','FDE_1s','ADE_2s','FDE_2s','RMSE_2s'):
                np.testing.assert_allclose(score[key],entry['scores'][split]['0'][key],rtol=1e-6,atol=1e-6)
            checks[path.name]={'rows':len(seen),'coverage':1.,'metrics_recomputed':True}
write_json(a.run/'audit.json',{'status':'passed','files':checks,'total_rows':sum(v['rows'] for v in checks.values())})
print('Audit passed:',len(checks),'files;',sum(v['rows'] for v in checks.values()),'rows',flush=True)

# Training venv contains PyTorch; the existing ROS/system environment provides plots.
import subprocess
subprocess.run([a.plot_python,str(Path(__file__).with_name('plot_classical_benchmark.py')),
                '--run',str(a.run),'--data',str(a.data)],check=True)

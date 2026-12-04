#!/usr/bin/env python3
"""Plot classical results using the system NumPy/Matplotlib environment."""
import argparse
import json
import numpy as np
from pathlib import Path
p=argparse.ArgumentParser()
p.add_argument('--run',type=Path,required=True); p.add_argument('--data',type=Path,required=True)
a=p.parse_args()
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
manifest=json.loads((a.data/'manifest.json').read_text())
fig=plt.figure(figsize=(18,11))
for i,family in enumerate(manifest['families']):
    ax=fig.add_subplot(2,4,i+1,projection='3d')
    names=[n for n,m in manifest['flights'].items() if m['split']=='test' and m['family']==family and m['noise_seed']==0]
    for name in names:
        f=np.load(a.data/'test'/(name+'.npz')); xyz=f['truth']-f['truth'][0]
        ax.plot(*xyz.T,lw=1); ax.scatter(*xyz[0],s=12,color='green')
    ax.set(title=family,xlabel='X (m)',ylabel='Y (m)',zlabel='Z (m)')
fig.suptitle('Eight complex maneuver families: independent flights, relative to start')
fig.subplots_adjust(left=.03,right=.94,bottom=.07,top=.92,hspace=.35,wspace=.25)
fig.savefig(a.run/'trajectories.png',dpi=160); plt.close(fig)
fig,axes=plt.subplots(1,2,figsize=(13,5),sharey=True)
results=json.loads((a.run/'results.json').read_text())
for name,entry in results.items():
    for ax,split in zip(axes,('test','ood')):
        ax.plot(np.arange(1,21)*.1,entry['scores'][split]['0']['step_DE'],label=name)
for ax,title in zip(axes,('In distribution','Frequency + drag + wind shift')):
    ax.set(title=title,xlabel='Forecast horizon (s)'); ax.grid(alpha=.2)
axes[0].set_ylabel('Flight-macro displacement error (m)')
axes[1].legend(fontsize=8); fig.tight_layout(); fig.savefig(a.run/'comparison.png',dpi=180)
print('Saved trajectories.png and comparison.png')

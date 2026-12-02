#!/usr/bin/env python3
"""Plot flight-macro errors from the formal baseline result file."""
import argparse
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

p=argparse.ArgumentParser(); p.add_argument('--run',type=Path,required=True)
a=p.parse_args(); results=json.loads((a.run/'results.json').read_text())
plt.rcParams.update({'font.size':10,'axes.spines.top':False,'axes.spines.right':False,'svg.fonttype':'none'})
fig,axes=plt.subplots(1,2,figsize=(12,4.9),sharey=True)
t=np.arange(1,21)*.1
for j,(name,entry) in enumerate(results.items()):
    for ax,split in zip(axes,['test','ood']):
        curves=np.asarray([r['step_DE'] for r in entry['scores'][split].values()])
        mean=curves.mean(0); color=plt.get_cmap('tab10')(j)
        ax.plot(t,mean,label=name,color=color,lw=1.8,ls='--' if name=='Hybrid-Reference' else '-')
        if len(curves)>1:
            sd=curves.std(0,ddof=1); ax.fill_between(t,mean-sd,mean+sd,color=color,alpha=.1)
for ax,title in zip(axes,['Independent flights: in distribution','Independent flights: joint distribution shift']):
    ax.set(title=title,xlabel='Forecast horizon (s)',xlim=(.1,2)); ax.grid(alpha=.18)
axes[0].set_ylabel('Flight-macro displacement error (m)')
fig.legend(*axes[0].get_legend_handles_labels(),loc='lower center',ncol=5,frameon=False,bbox_to_anchor=(.5,.005))
fig.suptitle('Pose-only UAV forecasting: 3 s history, 2 s prediction',fontsize=13)
fig.text(.5,.12,'20 independent flights / condition; 3 noise realizations / flight; bands: training-seed SD',ha='center',fontsize=9)
fig.tight_layout(rect=(0,.16,1,.95))
fig.savefig(a.run/'comparison.png',dpi=200)
fig.savefig(a.run/'comparison.svg')

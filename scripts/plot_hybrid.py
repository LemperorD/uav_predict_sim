#!/usr/bin/python3
"""Plot saved hybrid experiment metrics using the system Matplotlib environment."""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--results',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args = parser.parse_args()
    result = json.loads(args.results.read_text())
    methods = ['CV','CA','PoseGravity','PoseThrust','GRUPosition','GRU','HybridNoReg','Hybrid']
    colors = ['#a1a1aa','#cbd5e1','#60a5fa','#2563eb','#fcd34d','#f59e0b','#86efac','#059669']
    fig,axes = plt.subplots(2,2,figsize=(14,9),layout='constrained')
    for row,split in enumerate(['test','ood']):
        for col,metric in enumerate(['ADE','FDE']):
            ax = axes[row,col]
            values = [result['summary'][split][m][metric]['mean'] for m in methods]
            errors = [result['summary'][split][m][metric]['std'] for m in methods]
            bars = ax.bar(np.arange(len(methods)),values,yerr=errors,capsize=3,color=colors)
            ax.bar_label(bars,fmt='%.3f',padding=5,fontsize=9)
            ax.set_xticks(np.arange(len(methods)),methods,rotation=25,ha='right')
            ax.set_title(f'{split.upper()} | {metric}'); ax.set_ylabel('m (lower is better)')
            ax.set_ylim(0,max(values)*1.22); ax.grid(axis='y',alpha=.2); ax.set_axisbelow(True)
    c=result['config']
    fig.suptitle(f"Pose-history forecasting | dt={c['dt']}s, history={c['history']}, horizon={c['horizon']}\n"
                 f"Independent flights; seeds={result['seeds']}; bars: training-seed mean +/- SD",fontsize=14)
    fig.savefig(args.output,dpi=160)
    plt.close(fig)


if __name__ == '__main__':
    main()

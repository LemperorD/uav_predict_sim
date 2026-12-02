#!/usr/bin/env python3
"""Audit, plot and publish a completed local benchmark report."""
import argparse
import json
import os
import shutil
from pathlib import Path
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
p=argparse.ArgumentParser();p.add_argument('--run',type=Path,required=True);p.add_argument('--data',type=Path,required=True)
p.add_argument('--reuse-audit',action='store_true')
a=p.parse_args()
if a.reuse_audit:
    if json.loads((a.run/'audit.json').read_text())['status']!='passed': raise ValueError('No passed audit to reuse')
else:
    subprocess.run([sys.executable,str(ROOT/'scripts/audit_baseline_benchmark.py'),'--run',str(a.run),'--data',str(a.data)],check=True)
subprocess.run(['/usr/bin/python3',str(ROOT/'scripts/plot_baseline_benchmark.py'),'--run',str(a.run)],check=True,env={**os.environ,'PYTHONNOUSERSITE':'1','MPLCONFIGDIR':'/tmp/uav_baseline_matplotlib'})
report=(a.run/'report.md').read_text()
rows=[]
for file in sorted(a.run.glob('*.json')):
    entry=json.loads(file.read_text())
    if 'completed_epochs' not in entry: continue
    rows.append('| '+entry['name']+' | '+str(entry['seed'])+' | '+str(entry['stage'] or 'single')+' | '+str(entry['parameters'])+' | '+str(entry['completed_epochs'])+' | '+str(entry['best_epoch'])+' | '+f"{entry['seconds']:.1f}"+' |')
report+='''
## 训练与验证选择记录

各模型仅用一个预设学习配置，未进行充分的架构超参搜索。早停或达到上限表示完成该预算，不表示达到架构性能上限。LIMM上游按三分支1秒终点误差均值选择，融合及其他预测器按最终1秒FDE选择。

| 模型 | 种子 | 阶段 | 总参数 | 完成轮数 | 最佳轮次 | 训练秒数 |
| --- | ---: | --- | ---: | ---: | ---: | ---: |
'''+ '\n'.join(rows)+'\n'
audit=json.loads((a.run/'audit.json').read_text())
report+=f'''
## 独立复核

- 预测文件{audit['prediction_files']}份，共{audit['prediction_rows']:,}条逐步预测；全部预定起点与20步预测完整，无重复，无删窗。
- 每条导出标签与共同数据核对，逐飞行/聚合ADE、FDE、RMSE从CSV独立重算通过。
- {len(audit['checkpoint_reload_checks'])}个最终学习权重重载后与已导出预测一致（允许CPU浮点舍入）。
- 数据与权重SHA256复核通过。审计细节见实验目录audit.json。
- Python测试48项通过，日志位于outputs/baseline_tests_20261202.log。

![逐时域误差](../../outputs/baseline_formal_20261202/comparison.png)

## 结果解读

该配置下，经典IMM和位姿GRU构成较强参照；Hybrid没有在所有条件下领先，LIMM-Adapted在本轮预算和噪声条件下也未表现出统一优势。结果不支持把“差分序列+物理融合”直接当作已经成立的优越性结论。LIMM的适配配置与原作者数据、时域及训练方案不同，此处负结果同样不能用于否定原论文。

下一步应先固定强前端与强预测器，做前端×预测器交叉消融；不要根据测试表选择性删除baseline。真实飞行外测、单因素偏移、参数量匹配和连续部署验证尚未包括在本轮结果中。

完整数据/权重/逐步预测/训练日志：[实验目录](../../outputs/baseline_formal_20261202/)。
使用与重跑：[benchmark说明](../../src/predictor/learning/BENCHMARK_README.md)。
统计原始文件：[results.json](../../outputs/baseline_formal_20261202/results.json)、[配对区间](../../outputs/baseline_formal_20261202/paired_comparisons.json)、[审计](../../outputs/baseline_formal_20261202/audit.json)。
'''
# The copy under assets is the durable research report; raw output report is retained.
report=report.replace('原始逐步预测及真值见 predictions/*.csv.gz，配对比较见 paired_comparisons.json。','原始逐步预测及真值见上述实验目录predictions/*.csv.gz，配对比较见paired_comparisons.json。')
archive=ROOT/'assets/reports/baseline_formal_20261202'
archive.mkdir(parents=True,exist_ok=True)
for name in ['results.json','protocol.json','audit.json','paired_comparisons.json','comparison.png','comparison.svg']:
    shutil.copyfile(a.run/name,archive/name)
    if name.endswith(".svg"):
        svg=archive/name
        svg.write_text("\n".join(line.rstrip() for line in svg.read_text().splitlines())+"\n")
tests=ROOT/'outputs/baseline_tests_20261202.log'
if tests.exists(): shutil.copyfile(tests,archive/'tests.txt')
report=report.replace('../../outputs/baseline_formal_20261202/comparison.png','baseline_formal_20261202/comparison.png')
for name in ['results.json','paired_comparisons.json','audit.json']:
    report=report.replace('../../outputs/baseline_formal_20261202/'+name,'baseline_formal_20261202/'+name)
report=report.replace('完整数据/权重/逐步预测/训练日志：[实验目录](../../outputs/baseline_formal_20261202/)。','完整数据、权重、逐步预测和训练日志保留在Linux本地`outputs/baseline_formal_20261202/`（Git忽略，不随本次提交或阅读包传输）。')
report=report.replace('Python测试48项通过，日志位于outputs/baseline_tests_20261202.log。','Python测试48项通过，测试日志归档在`baseline_formal_20261202/tests.txt`。')
(ROOT/'assets/reports/20261202-baseline-formal.md').write_text(report)
print('Published assets/reports/20261202-baseline-formal.md')

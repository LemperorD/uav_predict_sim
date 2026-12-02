# 统一 baseline 正式仿真实验

输入仅历史含噪P/R，禁止机载速度/IMU/未来控制。3秒历史、50Hz原始观测；网络用确定性10Hz子集31帧。未来2秒20点，起点间隔.2秒。各滤波器逐起点重置。

九项baseline：CV、CA、IMM-P（CV/CA/水平CT）、原C++ Pose-KF、Dynamics-Const、GRU-P、GRU-Pose、Velocity-GRU、LIMM-Adapted。额外Hybrid-Reference仅作内部参考。

## 完整运行

在仓库根目录，使用新的输出目录（拒绝覆盖）：

```bash
PYTHONPATH=src/predictor/learning OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  .venv-limm/bin/python -u -m uav_benchmark.experiment \
  --data outputs/baseline_dynamics_data_20261202 \
  --output outputs/baseline_formal_20261202 --epochs 200
```

数据不存在时生成；已有数据复用。Python依赖沿用learning环境，只需NumPy/PyTorch；C++回放需要g++和Eigen。CPU单线程。训练种子11/22/33，每阶段最多200轮、patience20，按验证飞行宏平均1秒FDE恢复最佳权重。LIMM先训练三分支再冻结训练融合。

数据：24训练、8验证、20同分布测试、20偏移测试独立飞行；测试每条3个噪声版本。每条10秒50Hz。划分先于窗口；真值哈希检查不跨划分；归一化只拟合训练历史。生成器前向积分比推力/机体角速度，偏航独立于速度，含阻力/风扰动；偏移集增加频率、阻力和风。不声称真实气动仿真或实机验证。

## 参数与方法身份

- CV/CA及普通GRU使用相同末端二次拟合；候选6/10/16帧由验证CA 1秒FDE选择。Velocity-GRU用同窗长度进行逐历史时刻因果速度估计；选16帧时得到16个速度token，构造它们仍只访问共同的3秒位置窗口。
- Velocity-GRU：1层hidden48，预测速度增量并积分；不是原VECTOR逐项架构复现（原文包含2/3/5层、64/128/256宽度等配置）。原文速度可由传感器融合获得，本适配仅从位置估计。
- IMM-P：共同10维状态[p,v,a,yaw_rate]，完整模式交互/测量更新/似然；CV、CA、水平CT+垂直CV，预测保持后验模式概率。验证候选加速度噪声.3/1/3、stay .95/.99。不是Pliska整个拦截系统复现。
- Pose-KF：直接编译并调用原C++，验证过程方差1e-4/1e-3/1e-2，位置观测方差.15²，g=9.8。
- Dynamics-Const：原16维EKF、未知惯量模式；比推力随机游走验证候选.2/.5/1，其余默认。每窗151次观测更新；仅保持估计输入预测，不宣称识别真实力矩。
- LIMM：3层Transformer-LSTM、hidden32、heads4、FF128、dropout.1，保留完整三路+学习式IMM。窗口内第一位置归零；预测再加回该历史原点。训练尺度按训练历史窗口拟合，避免窗口接缝产生假差分。
- Hybrid-Reference：重训已有模型；不是本文尚未冻结的新方法。

## 产物

`protocol.json`记录参数/版本/数据和源码SHA256/选参/协议范围；`*.pt`保存最佳权重与训练记录。`results.partial.json`只用于中途恢复查看，完整结果以`results.json`及`protocol.status=complete`为准。

`predictions/*.csv.gz`保存每个起点每步预测/标签、flight_id/trajectory_id、训练种子、噪声种子、状态；available_t留空，表示离线精度任务，不伪造在线完成时间。`report.md`给出0.5/1/2秒指标及飞行聚类区间，`paired_comparisons.json`给出相对GRU-Pose的配对差异区间。

统计先独立飞行内平均其所有噪声版本和窗口，再平均飞行；RMSE在平方距离宏平均后开根。学习种子std不当作新飞行样本。CI固定2000次按独立飞行聚类bootstrap；配对CI固定各方法同组飞行。失败不删窗，当前正常条件遇非有限或缺失输出直接失败。

这些训练权重采用本benchmark封装格式。GRU/Hybrid/LIMM可通过`uav_benchmark.inference.load`重载并用31帧位姿输入；不直接交给旧worker，因为旧worker使用各模块原有检查点格式。Velocity-GRU暂未接入ROS worker。

## 检查

```bash
PYTHONPATH=src/predictor/learning .venv-limm/bin/python -m pytest src/predictor/learning/tests -q
```

正式主表仅覆盖预测baseline；不含真实飞行外测、连续在线延迟、新方法最终设计或神经微分前端重训。广义研究协议见`assets/docs/baseline_protocol.md`。


独立复核命令（完整运行结束后）：

```bash
PYTHONPATH=src/predictor/learning .venv-limm/bin/python scripts/audit_baseline_benchmark.py \
  --run outputs/baseline_formal_20261202 --data outputs/baseline_dynamics_data_20261202
PYTHONNOUSERSITE=1 /usr/bin/python3 scripts/plot_baseline_benchmark.py --run outputs/baseline_formal_20261202
```

审计逐行检查共同起点/预测时域覆盖、无重复、标签与统一数据一致、方法/训练种子/噪声分组一致；重新计算宏平均指标并重载每个学习模型最终权重。`source_snapshot/`保留运行源码，包括额外C++实现与头文件；`source_snapshot.json`记录编译器与Git上下文。

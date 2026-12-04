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

## 2026-12-03：复杂轨迹传统方法复现

独立入口不训练神经网络，复用现有算法并在验证集重新选择参数：

```bash
PYTHONPATH=src/predictor/learning OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  .venv-limm/bin/python -u -m uav_benchmark.classical \
  --data outputs/complex_dynamics_data_20261203 \
  --output outputs/classical_complex_20261203

PYTHONPATH=src/predictor/learning OPENBLAS_NUM_THREADS=1 \
  .venv-limm/bin/python scripts/inspect_classical_benchmark.py \
  --data outputs/complex_dynamics_data_20261203 --run outputs/classical_complex_20261203
```

固定3秒历史主表含CV、CA、IMM-P、位置KF、原C++ Pose-KF、Dynamics-Const、Dynamics-ZeroAlpha七项；位置KF调用同一个C++实现并关闭姿态驱动。Dynamics-ZeroAlpha与Const共享验证选定的EKF，仅改变未来旋转输入。连续表另报告Dynamics-Const、Dynamics-ZeroAlpha和Dynamics-RLS，滤波器保留该飞行全部已发生历史。RLS在积累足够更新前回退恒输入，不能将其连续结果混进有限历史主表。使用外部速度的旧ROS IMM不满足仅位姿协议，不作为IMM-P的替代。

新数据含八类机动：多频叠加、变频、启停、蛇形、螺旋、折返、升降俯冲、平滑组合。机动由目标速度驱动，姿态采用有限角速度及滞后跟踪，100 Hz积分平移和SO(3)，50 Hz保存；偏航独立变化。随机化相位、幅度、频率、初始状态、阻力及风，并叠加连续阵风。默认每条16秒，train/val/test/ood分别24/8/24/24条独立飞行；每个测试场景各3条独立飞行、每条3个噪声版本。OOD联合提高频率、阻力和风，不用于定位单因素因果作用。该数量是复杂轨迹扩展实验，尚不满足每类20条飞行的更大规模研究建议。

数据集自动生成，无需录屏或rosbag。每条`.npz`的`t,pose,truth`兼容统一学习benchmark；另存旋转、速度、加速度、机体系角速度及比推力用于诊断，推理只读取pose。导数为积分器参考量，不是电机气动真值。`manifest.json`保存划分、机动、参数、种子及哈希；同一真值的所有噪声版本留在同一划分。此数据可供后续统一学习模型重训，但旧学习权重不能代表已在复杂轨迹上完成训练。

`report.md`、`results.json`为有限历史主表；`continuous_results.json`为连续表；`per_family.json`按机动分组；`predictions/*.csv.gz`保存全部未来点。检查脚本独立核对共同起点、覆盖率、重复、真值和分组并从导出文件复算指标，输出`audit.json`和轨迹/误差图。输出目录必须不存在；原2026-12-02的数据和结果不变。

中断后可在同一条`uav_benchmark.classical`命令末尾加`--resume`。它核对数据与算法哈希、复用已完成的验证选择，并逐条检查已有预测文件；完整文件不覆盖，截断文件重新计算。复用文件的本轮批量耗时记为null，不伪造耗时。已经complete的实验拒绝续跑。

审计使用学习虚拟环境的NumPy/PyTorch，绘图自动调用已有的`/usr/bin/python3`及系统Matplotlib；其他环境可传`--plot-python /path/to/python`。也可单独运行`/usr/bin/python3 scripts/plot_classical_benchmark.py --data ... --run ...`。

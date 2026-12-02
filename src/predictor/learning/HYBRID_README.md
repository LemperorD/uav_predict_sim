# 基于位姿观测的混合驱动预测

本模块在现有 `src/predictor/learning/` PyTorch 环境中实现一个**论文启发的方法级复现**：位姿历史经 GRU 编码，网络预测未知控制的代理量，再通过可微平移动力学与 SO(3) 运动学积分得到未来位置。
[研究方案与参考文献](../../../assets/plan/20261119-hybrid-pose.md)；[实验报告](../../../assets/reports/20261119-hybrid-pose-experiment.md)。不宣称复现任何论文的原始表格数字。

## 为什么位姿可以帮助预测

已知目标几何尺度，并且相机标定/位姿估计已解决时，可以获得米制位置。位置历史提供速度和加速度信息，姿态提供推力轴 `b3 = R e3`，两者联合约束未来机动：

```
a = c R e3 - g e3 + r          c = T/m，质量归一化推力
p_next = p + dt*v + .5*dt²*a
v_next = v + dt*a
R_next = R Exp(dt*omega)
```

采用世界 Z 向上、机体 +Z 推力方向、四元数 `wxyz`（机体到世界）。`g=9.8` 与 fake_drone 一致。
不是 `g(R e3-e3)` 的恒定推力近似：推力大小、姿态变化和残差都可学习。
未来控制未知，无法唯一推断未来航迹；当前模型是确定性条件预测，尚不提供多模态概率或校准的不确定度。
已知几何尺寸不能推出质量、惯量或旋翼推力系数。本实现采用 `T/m` 避免假装已知质量，不使用虚构的电机转速。

## 模型与约束

- 默认历史20帧、dt=.1秒（历史跨度1.9秒），预测未来10帧（1秒）。只输入观测 XYZ 和四元数。
- 最后10个历史位置作二次最小二乘拟合，提供平滑 p0/v0/a0。初始推力由 `(a0+g e3)·b3` 估计，再截断。
- GRU（隐藏48）输入相对位置/5米、旋转矩阵前两列，共9维。使用旋转矩阵避免四元数符号跳变。
- 一次性预测每步推力 c、机体角速度 omega 和世界系加速度残差 r。控制头零初始化。
- `c∈[0,24.5] m/s²`，各角速度分量在 `±2 rad/s`，各残差分量在 `±2 m/s²`；配置存入权重。
- 姿态使用 SO(3) 指数映射；平移加速度取该步中点姿态，位置/速度采用恒加速度更新。姿态保持合法旋转。
- 损失为位置 MSE + `.01*(mean(r²)+.01*mean(jerk²))`。jerk由预测加速度差分除dt得到，包含物理单位，但权重是经验值。

这是平移动力学与旋转运动学的降阶模型，**没有**实现惯量矩阵/力矩/电机滞后方程。隐含控制和残差之间不可唯一辨识，不应将网络输出当作真实推力/控制指令。
积分保证位置/速度关系和旋转合法，控制与残差有界；速度、jerk 和环境避障没有硬约束。不是仅把物理公式放进损失的传统 PINN。

对照方法共用相同历史、初始状态估计、预测起点及未来标签：CV、CA、恒姿态等重力推力（PoseGravity）、恒姿态历史推力（PoseThrust）、位置 GRU（GRUPosition）、位姿 GRU（GRU）、混合模型（Hybrid）、去正则混合模型（HybridNoReg）。
纯 GRU 从 CV skip 加位置修正得到未来点，不作力/姿态约束。其参数为9,966，混合模型为11,926，尚未做参数量匹配。
这里的 PoseGravity 是 Python 中的运动假设基线，**不等同于现有完整 C++ Pose-KF 滤波器**。

## 训练和评估

使用 [原 learning 环境安装步骤](README.md)，以下命令在工作区根目录运行；输出目录必须不存在：

```bash
export PYTHONPATH="$PWD/src/predictor/learning${PYTHONPATH:+:$PYTHONPATH}"
.venv-limm/bin/python -m uav_hybrid.experiment generate \
  --data outputs/my_hybrid_data --position-std .15 --attitude-std .05
.venv-limm/bin/python -m uav_hybrid.experiment run \
  --data outputs/my_hybrid_data --output outputs/my_hybrid_run \
  --epochs 120 --seeds 11 22 33
PYTHONNOUSERSITE=1 MPLCONFIGDIR=/tmp/hybrid_plot /usr/bin/python3 scripts/plot_hybrid.py \
  --results outputs/my_hybrid_run/results.json --output outputs/my_hybrid_run/comparison.png
```

生成24条训练、8条验证、8条独立测试、8条频率偏移测试飞行，每条301个.1秒样本。
包括悬停、直线、圆周、螺旋、八字、正弦和垂直运动；振幅/相位/频率独立随机。
姿态构造与 fake_drone 相同，**偏航按现有 kinematic_source 的 `atan2(vy,vx)` 设置**。
OOD 仅将圆周、螺旋、八字和垂直运动的主频改到 .65–.9rad/s；悬停/直线/独立正弦不作该主频偏移。
这些属于现有仿真轨迹族的确定性离线生成，不是实际 ROS 运行，也不是气动仿真。

按整条飞行划分，无跨划分重叠窗口；拒绝内容完全重复的跨划分文件。
只从观测构造模型输入；未来 truth 只作标签。输入位置采用固定5米尺度，不拟合验证/测试数据。
每5帧一个窗口，每条飞行55个窗口。训练CPU单线程、固定种子、AdamW(lr=.002, weight_decay=.001)、batch128、梯度裁剪5。
最多120轮，验证位置 MSE 15轮无改善则早停，恢复最佳验证权重。无优化器续训功能。
`results.json` 保存种子/配置/逐飞行指标/逐步误差/数据SHA256；`.pt` 保存模型、训练/验证来源SHA256和每轮损失。
ADE 是所有未来点的平均欧氏距离，FDE 是1秒终点的平均欧氏距离，单位米；并非欧氏RMSE。
多种子误差条表示训练随机性，同一测试集复用，不代表独立测试集置信区间。

评估自己的 ROS 数据，直接使用现有的 `samples.csv`：

```bash
.venv-limm/bin/python -m uav_hybrid.experiment evaluate \
  --data outputs/your_sim/samples.csv \
  --checkpoint outputs/my_hybrid_run/Hybrid_11.pt \
  --output outputs/my_hybrid_run/your_sim_evaluation.json
```

必要列为 `t,measurement_x/y/z,measurement_qw/qx/qy/qz,truth_x/y/z`（实际为逗号分开的各列）。
可传单CSV或仅含飞行CSV的目录。每个文件一条连续飞行，时间严格递增、四元数有效；不要混入 `predictions.csv`。
按dt格点取第一条到达的观测，不用未来插值补历史；默认允许20%dt的格点迟到，超限离线报错、在线重新预热。
对高频ROS回放，标签与输入来自相同下采样行，实际间隔存在抖动，网络仍按名义dt积分。评估应记录这一差异。
文件至少需完整历史+预测区间。推理可不带 truth，`read_flight(...,require_truth=False)`。

## 统一可视化仿真

执行 `scripts/run_simulation.sh --config src/predictor/config/hybrid.yaml`；纯学习模型使用 `gru.yaml`。
配置字段、预热、权重与统计语义见[统一仿真说明](README.md#统一可视化仿真)。

## 独立 ROS 集成（可选）

先编译 C++ predictor；已构建工作区也可用 `cmake --build build/predictor --target predictor_node -j2`。
原节点增加 `/measurement_pose`（Odometry），只填含噪位置和含噪姿态；不填速度/加速度。`use_attitude: false` 时不发布。
保留 `/measurement_position` 的原有语义，供 LIMM 使用。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
export PYTHONPATH="$PWD/src/predictor/learning${PYTHONPATH:+:$PYTHONPATH}"
.venv-limm/bin/python -m uav_hybrid.ros_node --ros-args \
  -p checkpoint:="$PWD/outputs/my_hybrid_run/Hybrid_11.pt" \
  -p observation_topic:=/measurement_pose \
  -p prediction_topic:=/hybrid/prediction \
  -p predictions_csv:="$PWD/outputs/my_hybrid_run/online_predictions.csv" \
  -p observations_csv:="$PWD/outputs/my_hybrid_run/online_observations.csv"
```

另一个已source终端按原流程运行 `scripts/run_simulation.sh --config /absolute/config.yaml --headless`。
需要同一个 ROS_DOMAIN_ID。训练时间步应与推理一致。运行时间需超过预热，并保留完整未来区间才可评分。
预测输出为未来 XYZ Path，姿态字段为单位四元数占位；可在 RViz 查看 `/hybrid/prediction`。
本节独立节点的话题不接管统一仿真的统计；需要 Pangolin 和统一 metrics.json 时使用上面的统一入口。
CSV记录选项可省略，存在时拒绝覆盖。observations记录全部DDS位姿输入，供严格重放核验。

多模型在同一实际仿真CSV上评分，并核验在线预测与原始DDS输入重放完全一致：

```bash
.venv-limm/bin/python scripts/evaluate_hybrid_ros.py \
  --samples outputs/your_sim/samples.csv --run outputs/my_hybrid_run \
  --online outputs/my_hybrid_run/online_predictions.csv \
  --observations outputs/my_hybrid_run/online_observations.csv \
  --output outputs/my_hybrid_run/live_ros_evaluation.json
```

也可用 `StreamingPredictor.from_checkpoint(path)`；`update(timestamp,xyz,wxyz)` 消费高频输入，返回本次是否采样；`ready` 后调用 `predict()`。
时间逆序/非法输入报错；缺测重置预热；ROS节点遇到frame改变也会重置，不伪造缺失历史。

验证命令：

```bash
.venv-limm/bin/python -m pytest src/predictor/learning/tests -q
ctest --test-dir build/predictor --output-on-failure
# 已source ROS，测试独立DDS节点与离线推理的一致性
ROS_DOMAIN_ID=94 ROS_LOCALHOST_ONLY=1 .venv-limm/bin/python \
  src/predictor/learning/tests/hybrid_ros_smoke.py --checkpoint outputs/my_hybrid_run/Hybrid_11.pt
```

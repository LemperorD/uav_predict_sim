# 仅由位姿估计比推力、比力矩并在线预测

`uav_dynamics` 是独立的 NumPy 在线估计模块，无需训练权重。输入只有时间、三维位置、四元数，输出当前动力学状态、潜在输入及其标准差、在线输入关联矩阵，以及未来三维位姿。

## 动力学定义与可辨识边界

世界 Z 向上，机体 +Z 沿推力方向，R 从机体系变换到世界系，四元数顺序 wxyz。位置以 m、时间以 s 为单位，角度为 rad，默认 g=9.8，与当前 fake_drone 一致。

```text
p_dot = v
v_dot = c R e3 - g e3                  c = T/m，单位 m/s²
R_dot = R [omega]x
omega_dot = mu - J^(-1)(omega × J omega)
mu = J^(-1) tau                       单位 rad/s²
```

旋转方程来自标准刚体 Euler 方程；参见 [Lee, Leok, McClamroch](https://arxiv.org/abs/1003.2005)，此处转换为 Z 向上的约定。不包含风、阻力、地效、陀螺转子力矩或电机滞后。

**比力矩必须明确如何归一化。** 本实现的 mu 是惯量归一化力矩 J⁻¹tau；如果定义为 tau/m，则还需要 J/m，不能直接作为角加速度。

在理想连续位姿、已知重力和无外力条件下：

```text
c = (p_ddot + g e3) · R e3
omega = vee(R^T R_dot)
alpha_eff = omega_dot
```

真实含噪位姿需要因果滤波，不能直接对噪声二次差分。姿态只给推力方向；推力大小还需要位置曲率。

若 J 的对角比例已知，则由 omega、alpha_eff 得到条件比力矩 mu。J 的共同尺度会在耦合项中抵消，因此只需惯量比。
若 J 未知，对任何候选 J 都可构造 tau=J alpha_eff+omega×J omega，产生相同的位姿。**任意未知力矩与未知惯量不能仅由位姿同时唯一辨识**，角运动激励再丰富也不能消除这个结构歧义。

因此提供两种显式模式：

- 默认不指定 `inertia_ratio`：估计 alpha_eff=omega_dot，输出类型为 `effective_angular_acceleration`。它是可观测的等效旋转输入；不称为真实物理比力矩。
- 指定对角 `inertia_ratio=(Jx,Jy,Jz)`：估计 mu，并在预测中保留完整刚体耦合项。输出类型为 `conditional_J_inverse_tau`。这些惯量比是使用者提供的假设，**不是估计器辨识所得**。

如果实际机体系不是惯性主轴、惯量非对角，目前的三参数模式不适用。没有质量/惯量尺度，不输出 N 或 N·m，也不能辨识旋翼分配矩阵。

## 在线滤波与关联辨识

16 维误差状态为 `[delta_p(3),delta_v(3),delta_theta(3),delta_omega(3),delta_c(1),delta_u(3)]`，姿态本体用旋转矩阵保存，采用右乘 SO(3) 误差、位姿观测更新、Joseph 协方差更新及姿态误差重置。

潜在输入在滤波中使用随机游走；小步中点姿态积分平移与角运动。默认每步不超过 .02 s，连续过程噪声使用二阶状态转移和中点噪声积分近似。

默认测量噪声每轴位置 .15 m、局部旋转向量 .05 rad；比推力与旋转输入的随机游走扩散分别为 .5 与 .15（每 sqrt(s)）。位置与角速度另有 .05 的小过程扩散，供离散模型误差使用，不代表风阻项。
这些默认值用 seed=7 的 gentle/vertical 两个 12 秒开发场景检查后固定，正式测量噪声种子为 11/22/33。开发试验不是惯量标定，也不是广泛超参优化。

预热 3 秒后，每 .1 秒用最新滤波结果更新递推最小二乘（RLS）：

```text
z = [c-g, u_x, u_y, u_z]
z[k+1] = A z[k] + epsilon
```

A 是 4×4，可表达自相关和跨通道时间关联；遗忘因子 .995、初始协方差 10I、先验 A=I，无截距。它只拟合已估计潜在输入的预测关联，不是推力导致力矩的因果证据，不是控制器/电机物理参数辨识。滤波后的样本存在时间相关和自变量误差，RLS 的系数有偏；也不保证在弱激励下收敛到物理真值。

预测时对 A 做 SVD，将奇异值截为不超过 1，得到收缩转移矩阵，避免多步外推爆炸。保存原始 A 与实际使用的转移矩阵；二者可能不同。该收缩约束在当前 SI 数值坐标中施加，跨通道系数与单位尺度有关，不应解释为物理常数。少于 20 次关联更新时退回恒控制。
滤波仍使用随机游走，A 只影响未来预测，便于将“状态估计收益”和“未来控制模型收益”分开比较。

比推力限制为 [0,3g]，旋转输入每轴 ±20 rad/s²。这是估计可行域投影，投影后的协方差仅是局部近似。标准差未经覆盖率校准，不是未来路径的置信区间。

所有预测函数均不修改滤波器。非递增时间戳、非有限输入及零四元数报错；相邻观测间隔超过 .25 s 时清空滤波和关联辨识并重新预热。没有未来插值或平滑回填；RLS 对非规则时间间隔仅作近似，关联更新间隔超过 .15 s 时不拼接该转移样本。

## 使用 API

在项目根目录：

```python
# 启动脚本前设置 PYTHONPATH=src/predictor/learning
from uav_dynamics import Config, DynamicsEstimator

estimator = DynamicsEstimator(Config())
# 已知惯量比时，替换为 Config(inertia_ratio=(1., 1.15, 1.8))
for t, xyz, wxyz in observations:
    if estimator.update(t, xyz, wxyz):
        current = estimator.estimate()
        trajectory = estimator.predict(step=.1, count=20, mode='identified')
        # trajectory['position']: (20,3)，trajectory['quaternion']: (20,4)
```

预测模式：`CV`、`CA`、`zero_torque`、`constant`、`identified`。所有方法从同一个当前滤波状态出发。
CV/CA分别保持速度/世界加速度；它们用于位置预测对照，其返回的旋转积分不应视作与 CV/CA 平移联合满足刚体动力学。`zero_torque` 在未知惯量模式下实际指零等效角加速度，仍保留当前角速度；已知惯量时是真正的零 mu，仍保留陀螺耦合。

## 实验与已有 CSV 回放

模块本身只依赖 NumPy；可用现有 `.venv-limm/bin/python`。输出目录必须不存在，避免覆盖历史结果。

```bash
export PYTHONPATH="$PWD/src/predictor/learning${PYTHONPATH:+:$PYTHONPATH}"
OPENBLAS_NUM_THREADS=1 .venv-limm/bin/python -m uav_dynamics.experiment run \
  --output outputs/my_dynamics --duration 24 --seeds 11 22 33

OPENBLAS_NUM_THREADS=1 .venv-limm/bin/python -m uav_dynamics.experiment evaluate \
  --samples outputs/hybrid_pose_final_ros_20261119/samples.csv \
  --output outputs/my_dynamics_replay
```

CSV 必需列为 `t,measurement_x,measurement_y,measurement_z,measurement_qw,measurement_qx,measurement_qy,measurement_qz,truth_x,truth_y,truth_z`；truth 仅用于评分，实时 API 不需要。直接消费每条位姿，按实际 dt 滤波，不读取 CSV 中的测量速度/真值速度或 `twist.angular`。

生成器包含 hover、vertical、gentle、aggressive、yaw_spin、thrust_step 六种输入；姿态与比推力解析给定，位置独立以 .002 s 小步前向积分，力矩真值由解析角加速度和 Euler 方程得到。是无阻力刚体输入实验，不是闭环旋翼/电机可行性验证。所有正式种子复用同一场景的真值轨迹，仅观测噪声独立；不是独立飞行参数的泛化实验。

默认50 Hz、24秒、预热3秒；每.2秒作一次.1秒步长的2秒预测。数据和估计逐帧写 CSV；结果写 results.json，包含逐场景/种子指标、来源 SHA256、代码 SHA256、配置及关联矩阵。ADE 为所有未来点欧氏距离均值，FDE 为指定终点距离均值，均非 RMSE。状态/输入误差用欧氏 RMSE（旋转向量三个分量平方和再平均开根号）。

合成结果总体的 `flight_sd` 混合了场景差异和噪声种子差异，不是均值的置信区间；按场景聚合时可计算噪声种子标准差。历史 ROS CSV 没有真实力矩，不能验证比力矩估计精度。

可视化：

```bash
PYTHONNOUSERSITE=1 MPLCONFIGDIR=/tmp/dynamics_plot /usr/bin/python3 scripts/plot_dynamics.py \
  --run outputs/my_dynamics --replay outputs/my_dynamics_replay \
  --output outputs/my_dynamics/analysis.png
```

## ROS2 在线接口

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
export PYTHONPATH="$PWD/src/predictor/learning${PYTHONPATH:+:$PYTHONPATH}"
PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 /usr/bin/python3 -m uav_dynamics.ros_node --ros-args \
  -p observation_topic:=/measurement_pose \
  -p prediction_topic:=/dynamics/prediction \
  -p observations_csv:="$PWD/outputs/my_observations.csv" \
  -p estimates_csv:="$PWD/outputs/my_estimates.csv" \
  -p predictions_csv:="$PWD/outputs/my_predictions.csv"
```

另一终端按原流程运行 `scripts/run_simulation.sh --config /absolute/config.yaml --headless`。`/measurement_pose` 必须提供同一世界系的含噪位姿。

- `/dynamics/prediction`：nav_msgs/Path，完整未来位置和预测姿态。
- `/dynamics/estimated_inputs`：std_msgs/String JSON，含 c、旋转输入、输入类型、当前标准差、关联矩阵及样本数。
- 已知惯量比例：再传 `-p use_inertia_ratio:=true -p 'inertia_ratio:=[1.0,1.15,1.8]'`。
- 每个 Config 字段（惯量比除外）都有同名 ROS 参数。预测参数为 prediction_step、prediction_count、prediction_interval、prediction_mode。
- 默认每 .1秒发布20步预测；frame改变会重新预热。CSV拒绝覆盖已有文件。

此模块使用独立 ROS 节点，尚未注册到 C++ predictor 工厂或 Pangolin 算法菜单。原节点 metrics.json 仍属于原 C++ 方法；新方法请用本模块 CSV/JSON。

验证：

```bash
OPENBLAS_NUM_THREADS=1 .venv-limm/bin/python -m pytest src/predictor/learning/tests -q
source /opt/ros/humble/setup.bash
ROS_LOG_DIR=/tmp/dynamics_ros_logs PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 \
ROS_DOMAIN_ID=96 ROS_LOCALHOST_ONLY=1 /usr/bin/python3 src/predictor/learning/tests/dynamics_ros_smoke.py
```

[本次实验报告](../../../assets/reports/20261130-dynamics-experiment.md)

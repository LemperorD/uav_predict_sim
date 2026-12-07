# 预测方法实现审查报告（2026-12-08）

> 范围：`src/predictor` 全部预测器与 ROS 节点、离线回放工具、测试，以及
> `src/predictor/training`（uav_training / uav_limm）与 `scripts/` 下全部评测/录制脚本。
> 方式：三路独立只读审查（C++ 核心预测器 / GP·节点·回放 / Python 训练与评测）+
> 主审逐条复核（对照源码、交叉引用训练产物与配置文件）。**本报告只描述问题，不含代码修改。**
>
> 严重度：🔴 严重（结果错误/会崩溃）· 🟠 重要（特定条件下出错/训练推理不一致）
> · 🟡 次要（健壮性/一致性缺陷）· 🔵 建议（文档/可维护性）。

## 0. 总览

| ID | 位置 | 严重度 | 类别 | 一句话 |
|----|------|--------|------|--------|
| 01 | `gaussian.py:17` ↔ `benchmark_px4_gazebo.py:93-99` | 🟠 | 训练/推理一致性 | **`dynamics_gp` 已发布模型用精修动力学参考训练，评测却用默认参考推理**（详见 §1.1） |
| 02 | `gaussian_predictor.cpp:131-136` | 🔴 | 数值稳健性 | gpr 最后两帧间隔 >0.5 s 时 `short_duration=0` 除零 → NaN → 节点终止 |
| 03 | `Pose-KF.cpp:23` | 🔴 | 坐标与物理 | `world_up_sign` 乘在整个向量上，NED 下水平加速度反向、悬停不抵消重力，且测试固化了错误行为 |
| 04 | `gaussian.py:19,25` ↔ `replay.cpp:113` | 🟠 | 训练/推理一致性 | `conditioned_intent` 14 维特征与训练管线 13 维/20 列解析矛盾，无训练入口，端到端不可用 |
| 05 | `dynamics_predictor.cpp:127-143` | 🟡 | 数值稳健性 | 缺 `isfinite` 保护：`elapsed=Inf` 通过检查（ceil→int 未定义行为）；姿态 `norm()` 上溢得到零四元数 |
| 06 | `predictor_node.cpp:390-414` | 🟡 | ROS 消息布局 | `Float64MultiArray` 的 `dim[*].stride` 违反 ROS 约定（dim0 应 5/37、dim1 应 1），布局消费者会读错 |
| 07 | `predictor_node.cpp:300-307,376-382` | 🟡 | ROS 消息内容 | `dynamics` 算法的 `/prediction` 路径姿态恒为单位四元数（`predictStates` 被 `inputs_pub_` 门控） |
| 08 | `kinematic_predictor.cpp:35-57` | 🟡 | 数值稳健性 | `span` 无下限保护，近重复时间戳时归一化时间爆炸、速度病态 |
| 09 | `kinematic_predictor.cpp:20` | 🟡 | 状态机 | 裁剪保底 2 帧，CA 要求 3 帧：滑动窗口可使 CA 从 ready 变为 not-ready |
| 10 | `gaussian_predictor.cpp:165` ↔ `predictor_node.cpp:35` | 🟡 | 配置耦合 | GP 模型硬校验 `history==warmup`（=3.0），节点默认 `dynamics_warmup=0.5`，未覆盖 yaml 的 GP 配置直接加载失败 |
| 11 | `gaussian_predictor.cpp:63-66` ↔ `dynamics_intent.cpp:74` | 🟡 | 特征管线 | warmup <1.125 s 时意图拟合静默回退，`restoring_rate_squared` 恒 0，conditioned_intent 退化为普通 GP 且无告警 |
| 12 | `Pose-KF.cpp:52-57` | 🟡 | 数值/状态机 | 首帧协方差用 `Identity()` 而非测量噪声方差，收敛期不确定度人为偏大 |
| 13 | `dynamics_predictor.cpp:114-115` | 🟡 | 一致性 | 速度/角速度过程噪声硬编码 `.0025`，未进 `DynamicsSettings`，与其余可配置噪声不统一 |
| 14 | `dynamics_predictor.cpp:73-74 vs 84` | 🟡 | 数值 | `advance()` 中点用未衰减输入、终点用衰减输入，启用 `rotational_input_decay_time` 时不一致 |
| 15 | `replay.cpp:51-53` | 🔵 | 参数校验 | `history_seconds` 未做 `isfinite/≥0` 校验，`*_features` 路径无构造器兜底 |
| 16 | `gaussian_predictor.cpp:182` | 🔵 | 文件解析 | 未校验 `lower_` 为下三角，损坏的 Cholesky 因子静默给出错误协方差 |
| 17 | `predictor_node.cpp:399,417` | 🔵 | 时间语义 | covariance/inputs 消息首元素是「epoch 秒的 double」，README 却称「目标 ROS 时间戳」 |
| 18 | `learned_predictor.cpp:95` | 🔵 | const 正确性 | `predict() const` 经 `unique_ptr` 调用非 const 的 torch `forward`，const 语义被破坏 |
| 19 | `predictor_node.cpp` receive() | 🔵 | 节点健壮性 | `filter_->update()` 与预测有限性检查无 try/catch，预测器抛异常直接终止节点进程 |
| 20 | `dynamics_predictor.cpp:17,80` | 🔵 | 一致性 | Dynamics 硬编码 Z-up，与 Pose-KF 的 `world_up_sign`（NED 支持）不一致 |
| 21 | `dynamics_intent.cpp:64-66` | 🔵 | 一致性 | 意图拟合以**滤波后**当前位置为基准、用**原始观测**位置/姿态做样本，混用两套数据 |
| 22 | `dynamics_predictor.cpp:48-59` | 🔵 | 状态机 | `reset()` 未重置 `last_time_`（当前无路径读到，属隐患） |
| 23 | `benchmark_dynamics_intent.py:30-46` | 🔵 | 评测语义 | `rotation_input` 真值是仿真体轴角速度的数值导数，与预测的「等效角加速度」在无惯量假设下一致，但命名应注明为数值微分真值 |
| 24 | `dataset.py:17` | 🔵 | 评测方法 | `forecast_origins` 原点步长硬编码 `10`（0.2 s），与 `SAMPLE_INTERVAL` 无关联、无注释 |
| 25 | `dataset.py:17` + `benchmark_px4_gazebo.py` | 🟡 | 评测方法 | 3 s 窗口 × 0.2 s 原点步长 → 相邻窗口重叠 ~93%；`windows` 计数被当作独立样本量上报（指标按 flight 聚合，无偏） |
| 26 | `benchmark_px4_gazebo.py:46-47` | 🟡 | 数值 | `0.02` 浮点误差使重采样网格丢弃最后一个点（~20 ms 真值），与 `duration_s` 名义不一致 |
| 27 | `record_px4_gazebo.py:61,112-121` | 🟡 | 脚本健壮性 | 墙钟 deadline 判 SITL 超时（慢于实时会误报）；失败路径仍写出未标记的部分 ground_truth.csv |
| 28 | `scenarios.py:96,103` | 🔵 | 评测语义 | `noise` 切分（0.30 m/0.10 rad）对解析基线是**参数失配**、对学习模型是**噪声外推**，两类 OOD 语义未在结果中区分 |
| 29 | `neural.py:22,31,76-86` | 🔵 | 训练 | GRU 的 10 样本拟合窗与 `velocity/5` 缩放硬编码；`fit_scalers` 注释与实现（逐窗口）不符 |
| 30 | `run_simulation.py:116` | 🔵 | 脚本健壮性 | 用日志子串 `[ERROR]` 判失败，良性日志可误判 |
| 31 | `benchmark_px4_gazebo.py:145-148` | 🔵 | 脚本健壮性 | short-replay 分支 `tobytes()` 未显式 `dtype=np.float64`；`check=True` 丢失 stderr |

## 1. 关键问题详述

### 1.1 训练/推理参考轨迹不一致：`dynamics_gp`（ID 01，🟠 重要）

这是本次审查发现的**对已发布数字影响最大**的问题，主审对三份训练产物逐一溯源后核实：

- 已发布的 `outputs/dynamics_gp_comprehensive_20261207.7PCIGb/models/dynamics_gp.gp`（软链到
  2026-12-06 诊断实验）由自定义管线 `gp_experiment.py` + `replay_gp.cpp` 训练；该管线把
  **精修动力学参数** `[1.25, 0, 1.0, 1e-4, 0.12, 0.06]`（`multitrajectory_pose_kf_20261206/counts.json`
  的 `validation_settings`，与 `dynamics_refined.yaml` 完全一致）无条件传给**所有**模式的
  特征导出。即：**`dynamics_gp` 的 GP 学的是「真值 − 精修参考轨迹」的残差**。
- 而当前所有评测入口对 `dynamics_gp` 都用**默认动力学参考**推理：
  `benchmark_px4_gazebo.py:98-99`（`methods["dynamics_gp"] = (method, model, None)`，无
  propagation）、`uav_training/evaluation.py:116`（`replay(args.replay, method, history, model)`
  无 propagation）、以及本次统一实验 `scripts/benchmark_unified.py`。C++ 侧
  `GaussianFeatures::future()` 按 `settings_` 重建参考轨迹，因此推理参考 ≠ 训练参考，
  GP 修正被加在错误的名义轨迹上，系统性偏差 = 精修参考 − 默认参考。
- `refined_gp` 恰好自洽（训练与推理都带精修参考），但其复现性同样有隐患：**标准训练入口
  `gaussian.py fit()` 没有任何 propagation 参数**，用标准管线重训 `refined_gp` 会静默退化为
  默认参考，与推理端再次失配。

修复方向（描述）：给 `gaussian.py fit()` 增加 `dynamics_propagation` 透传参数；评测端要么用
与训练一致的参考重训 `dynamics_gp`，要么在 `benchmark_px4_gazebo.py`/`evaluation.py` 中为
`dynamics_gp` 显式传入与训练一致的 propagation，并在 provenance 中记录参考轨迹参数。

### 1.2 gpr 近期速率除以零（ID 02，🔴 严重）

`gaussian_predictor.cpp:131-136`（pose 分支）：

```cpp
const auto recent = std::lower_bound(poses_.begin(), poses_.end() - 1, last.timestamp - .5, ...);
const double short_duration = last.timestamp - recent->timestamp;   // 可为 0
const Eigen::Vector3d recent_velocity = (last.position - recent->position) / short_duration;
```

当最后两帧间隔 ∈ (0.5 s, 1.0 s]（真实系统一次丢帧/抖动即可发生，且 `max_gap_=1.0` 不会触发
reset）时，`lower_bound` 在 `[begin, end-1)` 内找不到 ≥ `last-0.5` 的帧，返回 `end()-1` 即
末帧自身 → `short_duration = 0` → inf/NaN 特征 → NaN 后验均值。节点侧
`predictor_node.cpp:309-314` 的有限性检查会 `throw` 直接终止节点；`replay` 会把非有限值写入
stdout 被 Python 拒绝。均匀 0.02 s 基准输入不会触发，故现有测试未覆盖。

### 1.3 Pose-KF 的 `world_up_sign` 作用域错误（ID 03，🔴 严重）

`Pose-KF.cpp:23`：

```cpp
acceleration = world_up_sign * gravity * (axis - UnitZ());   // 现行
// 应为:       gravity * (axis - world_up_sign * UnitZ());
```

`world_up_sign` 只应作用于悬停/重力方向（`up_world = sign * UnitZ()`）。现行写法在 NED
（sign = −1，代码与 `simulation.yaml` 明确支持的 down-positive 模式）下：水平加速度**反向**
（向 +X 倾斜得到 −X 加速度）；悬停时 `axis = −UnitZ` 得到 `−g·(−2·UnitZ) = 2g` 向下的净
加速度，而非零。ENU（默认 +1）路径不受影响。`test/test_pose_kf.cpp:60-62` 明确断言了该
镜像行为（`down.predict().back() ≈ o.position − .45·acceleration`），**测试固化了 bug**，
应连同测试一起修正并补充「NED 悬停净加速度为零」的物理断言。

### 1.4 `conditioned_intent` 端到端不可用（ID 04，🟠 重要）

C++ 侧支持 14 维输入（13 维基础特征 + `restoring_rate_squared`），`replay.cpp:113` 对该模式
导出 21 个 double/点；但训练侧 `gaussian.py:19,25` 硬编码 `reshape(-1, 20)` 与
`points[:, :13]`，既不会读第 14 个特征，也会把 21 列导出错误重排；且 `__main__.py` 的
`MODELS`/`train` 入口只有 `gpr`/`dynamics_gp`，`dynamics_intent_gp` 与
`dynamics_intent_conditioned_gp` 根本没有训练入口。结论：该模式无法由现有管线产出模型；
手工构造文件也会因维度错位被 C++ 拒绝或静默读错。

### 1.5 其余按类别

**数值稳健性（🟡）**
- ID 05：`DynamicsPredictor::update` 只查 `elapsed <= 0`，`Inf` 会通过（`ceil(Inf/step)→int`
  为未定义行为）；姿态检查缺 `std::isfinite(norm)`，上溢 norm 经 `normalized()` 得到零
  四元数 → NaN 旋转。对照 `Pose-KF.cpp:43,46` 两处都有 `isfinite` 检查。
- ID 08/09：Kinematic 的 `span` 无下限；裁剪保底 2 帧与 CA 的 3 帧要求矛盾。
- ID 12/13/14：Pose-KF 首帧协方差 Identity；动力学过程噪声硬编码 `.0025`；`advance()`
  中点/终点衰减不一致。

**ROS 节点与消息（🟡）**
- ID 06：`layout.dim[0].stride` 被写成总元素数、`dim[1].stride` 写成行宽；ROS 约定是
  `dim[0].stride = 行宽`（5/37）、`dim[1].stride = 1`。当前无消费者不受影响，任何按 layout
  解析的订阅者（numpy reshape 等）都会读错。
- ID 07：`dynamics` 算法不发姿态（恒等四元数）——`predictStates` 分支被 `inputs_pub_`
  （仅 `dynamics_intent` 创建）错误门控。
- ID 10/11：GP warmup 硬校验 vs 节点默认 0.5；intent 特征在 warmup <1.125 s 时静默退化。
- ID 17/19：时间戳语义混用（epoch 秒 double vs ROS Time）；receive() 无异常保护。

**训练与评测（🟡/🔵）**
- ID 23-28、30-31：rotation_input 真值语义、窗口重叠与样本量上报、重采样尾点丢失、
  录制脚本墙钟超时、noise 切分双重 OOD 语义、GRU 硬编码、日志子串判失败、tobytes dtype。

## 2. 测试覆盖缺口

- 无 GP 模型文件解析边界测试（kind/rows/scale/非半正定/非下三角/history 不匹配，见 ID 16）。
- 无 GP 数值基准测试（手工小模型验证后验均值/方差/联合协方差）。
- 无 `replay.cpp` 二进制 I/O 的 C++ 往返测试，无 21 列 conditioned_intent 导出测试（ID 04）。
- 无节点消息布局测试（metrics 17 字段顺序、Float64MultiArray stride，ID 06）。
- 无稀疏/掉帧输入下 gpr 的回归测试（ID 02 的触发条件）。
- 无 NED 物理正确性测试（现测试反而固化 ID 03 的错误行为）。

## 3. 经核实无问题的重要部分（避免重复排查）

- **GP 数学**：核向量、Cholesky 解方向、后验均值/方差公式（`max(0,1−‖L⁻¹k‖²)+scatter`）、
  联合协方差组装、右雅可比及其小角泰勒展开、输出顺序（位置加法 + 旋转右乘）均正确。
- **归一化与文件格式**：训练中心/尺度只由训练行拟合；`uav-gp-v1` 头部与矩阵写出顺序、
  行主序、6 维输出顺序与 C++ 解析完全一致；`scale_<=0` 与输出协方差半正定有校验。
- **回放协议**：`struct "=QQ"` 与 C++ 两个 `uint64_t` 一致；WXYZ 四元数全链路一致；
  窗口/提前量无 off-by-one（末原点 700 的未来切片止于索引 800）。
- **切分独立性**：真值哈希跨切分去重；trajectory_seed 按 split 偏移不重叠；`unseen` 用
  保留机动族；噪声 RNG 种子无碰撞。
- **动力学 ESKF**：卡尔曼增益用 `ldlt().solve` 无求逆；姿态误差动力学 `−skew(ω)`、右乘
  观测残差 `log(RᵀR_obs)`、重置 Jacobian `I − ½skew(δθ)`、惯量耦合项三处用法一致。
- **intent 模型**：`sampleForce` 在 t=0 处与初始值精确匹配；`yawRate` 的 `expm1` 形式、
  `world_alpha` 重建、`body_rate = Rᵀ(tilt_rate + yaw·z)` 的解析/有限差分一致性经手推与
  接口测试双重验证；stiffness 符号与 ridge 缩放正确。
- **学习模型 I/O**：LIMM/GRU 的采样网格、相对原点、`[1,31,3]` float32 布局与 C++
  `LearnedPredictor` 一致；TorchScript 元数据校验齐备。
- **metrics 索引**：0–16 字段顺序与 visualize 包的消费下标完全对齐。

## 4. 修复优先级建议（Top 10）

1. **ID 01**：统一 `dynamics_gp` 的训练/推理参考（或明确重训），并在 provenance 记录参考参数——
   它直接动摇已发布基准中 `dynamics_gp`（及依赖它的 `two_stage`）的结论。
2. **ID 03**：修 Pose-KF `world_up_sign` 并同步修正固化 bug 的测试。
3. **ID 02**：gpr 近期速率回退逻辑（丢帧场景会崩节点）。
4. **ID 04**：打通 intent GP 训练入口（14 维布局 + `MODELS` choices），或移除不可达分支。
5. **ID 05**：补 `isfinite` 保护（elapsed 与姿态 norm）。
6. **ID 06**：修正 Float64MultiArray stride。
7. **ID 07**：解耦 `predictStates` 与 `inputs_pub_`，让 `dynamics` 也发布姿态。
8. **ID 10/11**：GP 默认 warmup 对齐 + intent 特征退化告警。
9. **ID 25/24**：把原点步长定义为命名常量并修正 `windows` 样本量表述。
10. **ID 27**：录制脚本用仿真时间判超时、失败产物加标记。

## 5. 与本次统一实验的关联

本报告与 `outputs/unified_20261208/README.md` 配套阅读。需要说明的是：ID 01 意味着本次
（以及 12-07 以来的历次）PX4 与合成评测中 `dynamics_gp` 的数值是在**参考失配**条件下得到的，
其相对 `refined_gp` 的劣势可能部分源于此，而非纯算法差距；其余方法不受影响。
GP 家族 1–2 s 覆盖率近零的标定缺陷（见实验结果 README）与 ID 11/12/13 的噪声模型
一致性问题是同一方向，建议一并处理。

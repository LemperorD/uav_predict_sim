# C++ 预测器

输入为带时间戳的位置和可选姿态。统一基线只使用历史位置和姿态，从历史推断速度和角速度。坐标采用世界 Z 向上，(R) 从机体系变换到世界系，四元数存为 wxyz。

| 方法 | 工厂名 | C++ 实现 |
| --- | --- | --- |
| 恒速度 CV | `cv` | [位置窗口线性拟合](src/kinematic_predictor.cpp) |
| 恒加速度 CA | `ca` | [位置窗口二次拟合](src/kinematic_predictor.cpp) |
| Pose-KF | `pose_kf` | [位置滤波与姿态推力方向](src/Pose-KF.cpp) |
| 动力学传播 | `dynamics` | [误差状态 EKF 与动力学积分](src/dynamics_predictor.cpp) |
| LIMM | `limm` | [LibTorch 加载固定时域 TorchScript](src/learned_predictor.cpp) |
| VECTOR 风格 GRU | `gru` | [LibTorch 加载固定时域 TorchScript](src/learned_predictor.cpp) |
| 纯高斯过程回归 | `gpr` | [从位姿历史估计特征并回归未来位移和相对旋转](src/gaussian_predictor.cpp) |
| 动力学 + GP | `dynamics_gp` | [从名义轨迹构造特征、回归位姿残差](src/gaussian_predictor.cpp) |

## 动力学

[动力学与高斯过程残差预测公式](../../assets/docs/dynamics_gp_formulation_zh.md)给出误差状态、因果差分、指数衰减、GP 协方差和离线位置融合的推导。

令 (c=T/m)，(u=J^{-1}\tau_b)。状态为位置、速度、姿态、机体角速度、比推力和三维旋转输入。误差状态维数为 (3+3+3+3+1+3=16)。

```text
p_dot = v
v_dot = c R e3 - g e3
R_dot = R [omega]×
omega_dot = u - J^-1(omega × J omega)
```

给定正的对角惯量比例时，采用完整 Euler 耦合项。默认未知惯量模式下，(u) 表示等效角加速度，EKF 用位置和相对旋转创新修正状态。历史滤波中的比推力与旋转输入采用随机游走。默认未来保持比推力，并将未来旋转输入设零。在未知惯量模式中，这等价于保持当前机体角速度。可通过 `dynamics_inertia_ratio` 提供惯量比，并用 `dynamics_hold_rotational_input` 保持估计的旋转输入。积分采用中点姿态，内部最大步长 0.02 s。

可用下表参数试验因果差分和衰减传播。差分通过最近位姿的正则化三次拟合读取窗口右端的二阶导数，将位置加速度投影到机体推力方向，在姿态的局部旋转坐标中估计角加速度。它和 EKF 估计按权重混合，作为预测初值。历史 EKF 更新沿用原来的观测和噪声模型。

| ROS 参数 | 默认值 | 含义 |
| --- | ---: | --- |
| `dynamics_derivative_window` | `0.0` | 跨度以秒计的历史窗口，零关闭拟合 |
| `dynamics_thrust_derivative_weight` | `0.25` | 拟合比推力的混合比例，取值 0 到 1 |
| `dynamics_rotational_derivative_weight` | `0.25` | 拟合旋转输入的混合比例，取值 0 到 1 |
| `dynamics_derivative_jerk_penalty` | `0.001` | 归一化时间轴上的三阶项正则权重 |
| `dynamics_thrust_decay_time` | `0.0` | 比推力与悬停比推力之差的指数衰减时间常数，单位为秒 |
| `dynamics_rotational_input_decay_time` | `0.0` | 旋转输入衰减到零的指数时间常数，单位为秒 |

正的时间常数启用 `c(t) = g + (c₀ − g) exp(−t/τc)` 或 `u(t) = u₀ exp(−t/τu)`。时间常数为零时，比推力恒定，旋转输入沿用 `dynamics_hold_rotational_input` 的设置。已训练的 `dynamics_gp` 权重需要匹配生成特征时使用的参数。

验证集选出的试验配置在 [dynamics_refined.yaml](config/dynamics_refined.yaml)。该配置保留 EKF 的比推力估计，使用 1.25 秒窗口修正旋转输入，并以 0.12 秒和 0.06 秒为两个衰减时间常数。

```bash
scripts/run_simulation.sh --headless --config src/predictor/config/dynamics_refined.yaml \
  --output-dir outputs/dynamics_refined_run
```

## 残差 GP

`dynamics_gp` 对每个时距输入名义相对位置、相对旋转、世界系速度、机体系角速度及该时距，共 13 维。六维标签是未来真值减名义世界位置，再加上从名义姿态到真值姿态的旋转向量。位置加上 GP 后验均值前三维，姿态右乘后三维的指数映射。协方差由 GP 联合六轴模型给出，旋转块用右雅可比变换到预测姿态处。动力学在名义轨迹上积分，GP 在输出端修正。

纯 GPR 使用历史位移、相对转动、近期速度和角速度及时距，学习相对于末帧观测的整段位姿变化。两个 GP 使用相同的权重格式和核推理实现。它们都按固定历史窗口生成训练和部署特征。

## 编译与运行

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select predictor prediction_visualize --symlink-install \
  --cmake-args -DTorch_DIR=/absolute/path/to/libtorch/share/cmake/Torch
source install/setup.bash
scripts/run_simulation.sh --headless --output-dir outputs/new_run
```

预测器依赖 Eigen 和 Sophus。构建时可通过 `Sophus_DIR` 指定 Sophus 的 CMake 配置目录，或通过 `CMAKE_PREFIX_PATH` 指定提供 `sophus/so3.h` 和 `libSophus.so` 的旧版安装前缀。动力学和两项 GPR 使用 Sophus 的 SO(3) 指数与对数映射，姿态噪声通过指数映射转换为旋转。

`Torch_DIR` 也可指向训练环境中兼容 CPU Torch 的 CMake 配置目录。LIMM、GRU 要求 LibTorch。可用 `-DPREDICTOR_WITH_TORCH=OFF` 构建其余方法。C++ 节点直接加载导出的模型文件。

默认配置是 [simulation.yaml](config/simulation.yaml)。学习配置为 [LIMM](config/limm.yaml)、[GRU](config/gru.yaml)、[GPR](config/gpr.yaml) 和 [动力学 GP](config/dynamics_gp.yaml)。从[训练流程](training/README.md)导出模型，然后运行：

```bash
scripts/run_simulation.sh --config src/predictor/config/dynamics_gp.yaml \
  --headless --output-dir outputs/new_gp_run
```

GP 模型须匹配训练回放的动力学参数和历史窗口。当前统一协议使用 3 秒历史、输出间隔 0.1 秒、20 个未来点。LIMM 和 GRU 文件内保存了固定采样间隔和预测点数，C++ 加载时会核对。

## 输出

- `prediction` 是世界系 ROS Path。两项 GP 发布每点预测姿态。
- `prediction_covariance` 随 GP 路径发布，每行包含目标 ROS 时间戳和按行展平的 (6\times6) 协方差。顺序是 ([\delta p_x,\delta p_y,\delta p_z,\delta\theta_x,\delta\theta_y,\delta\theta_z])，前三维是世界坐标位置误差，后三维是预测姿态处的右局部旋转误差。
- C++ 调用 `GaussianPredictor::predictJointCovariance()` 可获得跨时刻联合协方差。
- `samples.csv`、`predictions.csv` 和 `metrics.json` 用于仿真回放与评分。训练及统一评测使用同一个 [C++ 回放入口](tools/replay.cpp)。

验证运行 `ctest --test-dir build/predictor --output-on-failure`。

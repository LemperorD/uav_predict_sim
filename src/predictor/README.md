# 轨迹预测数值仿真

当前视觉位姿输入的方法筛选与精度对比见[视觉位姿预测方法与差分精度](../../assets/docs/视觉位姿预测方法与差分精度.md)。需要外部速度观测的原IMM配置不属于直接接入方案；历史实验与配置仅供追溯。

本项目生成已知运动轨迹，通过引用的 `poscmd_2_odom` 运动学仿真器输出里程计，再加入观测噪声并执行可配置的 Pose-KF / KF / IMM 轨迹预测。Pangolin 实时显示真实轨迹、观测、滤波估计和未来预测，结束后导出误差统计、曲线图和录像。

## 编译

依赖 Ubuntu 22.04 / ROS 2 Humble、Eigen3、Pangolin、Python3 开发库、系统 Matplotlib 和 FFmpeg。Pangolin 需提前安装；matplotlib-cpp 已随 `src/visualize/third_party` 提供。

在工作区根目录执行，只构建数值仿真所需的包：

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install \
  --packages-up-to predictor prediction_visualize poscmd_2_odom \
  --executor sequential \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DPython3_EXECUTABLE=/usr/bin/python3
```

若 CMake 找不到 Pangolin，在构建参数中添加 `-DPangolin_DIR=/path/to/lib/cmake/Pangolin`。

## 启动一次仿真

先修改 `src/predictor/config/simulation.yaml` 中的 `output_dir`，为本次运行选择新的目录，然后执行：

```bash
scripts/run_simulation.sh
```

脚本自动加载 ROS 和本工作区环境。默认预热约 2 秒，然后运行 30 秒三维八字轨迹。Pangolin 左侧显示真实轨迹、含噪观测、滤波估计和未来预测，右侧显示位置/预测误差、位置协方差对角线，以及算法对应的速度误差或模型概率。鼠标可旋转、平移、缩放三维视角。

仿真结束后窗口自动关闭，脚本生成统计、曲线图与 MP4。提前关闭窗口会中止本轮仿真并报告失败。图形运行需要有效的 `DISPLAY` 和 OpenGL 环境。

使用自己的数值配置和显示配置：

```bash
scripts/run_simulation.sh \
  --config /absolute/path/to/simulation.yaml \
  --visualization-config /absolute/path/to/visualization.yaml
```

无图形环境时运行：

```bash
scripts/run_simulation.sh --config /absolute/path/to/simulation.yaml --headless
```

`--headless` 保留数值仿真、CSV、统计和离线曲线图，不打开窗口或生成视频。运行器拒绝覆盖已有数据；每轮修改 `output_dir`。使用固定 `noise_seed` 可固定噪声随机序列，实际采样时间仍受 ROS 调度影响。

## 两份配置文件

| 文件 | 内容 |
| --- | --- |
| `config/simulation.yaml` | 时长、轨迹、噪声、预测模型、输出路径、显示/录像开关、窗口尺寸与帧率 |
| `config/visualization.yaml` | Pangolin 浅色/深色主题、线宽、点大小、网格、相机、曲线纵轴范围和显示开关 |

默认使用上述两份文件。`--config` 和 `--visualization-config` 可以分别替换它们，省略显示配置参数时继续加载默认的 `visualization.yaml`。显示配置采用 `prediction_viewer.ros__parameters` 结构；同名参数优先使用显示配置。修改显示参数后重新启动生效，不需要重新编译。

`output_dir`、`input_csv` 和 `ffmpeg_path` 的相对路径以数值配置所在目录为基准；CSV、日志、图像、录像帧等输出路径以 `output_dir` 为基准。支持绝对路径和含空格路径。每轮的 `resolved.yaml` 保存解析后的数值参数与显示参数。

### 切换浅色/深色主题

在 `config/visualization.yaml` 中只需修改一个参数：

```yaml
prediction_viewer:
  ros__parameters:
    theme: light   # light 为浅色，dark 为深色
```

背景、文字、轨迹、误差曲线与四旋翼配色会统一切换，无需配置 RGB。修改后重新启动生效。录像采用同一主题；离线 `summary.png` 使用独立的 Matplotlib 样式。

### 调整窗口大小

运行时可以拖动窗口边框或最大化，三维视图、曲线区、相机投影和文字布局会跟随实际窗口大小调整。相机的鼠标旋转和平移结果会保留。

初始窗口大小在 `simulation.yaml` 中设置，单位为像素：

```yaml
    window_width: 1280
    window_height: 800
```

宽高为正整数，允许奇数。录像帧保留采集时的实际窗口尺寸；最终 MP4 固定为初始窗口尺寸（奇数向上补齐为偶数），缩放后按比例完整放入画布，必要时补边，避免裁切与视频尺寸变化。窗口调整不会改变数值仿真结果。

常用字段：

| 参数 | 作用 |
| --- | --- |
| `theme` | `light` / `dark`，统一切换整个实时面板的配色 |
| `trajectory_line_width` | 轨迹线宽，像素 |
| `observation_point_size`、`estimate_point_size` | 观测点和当前位置点的大小，像素 |
| `show_grid`、`show_legend`、`show_uncertainty` | 网格、标题/图例/时间、三轴 2σ 线段开关 |
| `grid_extent`、`grid_spacing` | 地面网格半径和间隔，m |
| `camera_eye`、`camera_target` | 初始相机位置与观察目标，世界坐标系，m，Z 轴向上 |
| `camera_focal_length` | 初始焦距，像素，越大视角越窄 |
| `error_plot_max`、`covariance_plot_max` | 初始误差/协方差纵轴上限，m / m² |
| `max_track_points` | 窗口保留的最近轨迹点数，不截断 CSV |

## 查看四旋翼姿态

启动数值仿真后，Pangolin 左侧默认显示随位置和姿态运动的四旋翼。模型资源位于 `src/visualize/meshes/`：原始资源为 `hummingbird.mesh`，运行时读取转换后的 `hummingbird.ply`。详见 [模型来源与转换说明](../visualize/meshes/README.md)。

`visualization.yaml` 中可调整：

```yaml
    show_drone: true
    drone_pose_source: truth
    drone_scale: 2.0
    show_drone_axes: true
    drone_axis_length: 0.45
```

默认 `truth` 使用仿真里程计的位置和四元数；`estimate` 使用滤波输出，观察估计姿态时请保持数值配置中的 `use_attitude: true`。不使用轨迹切线或速度方向代替姿态。仿真器根据加速度和偏航构造运动学姿态，这里显示该姿态，未引入额外动力学。

机头橙色箭头沿机体系 +X，三根坐标轴 X 红、Y 绿、Z 蓝，随机体一起旋转。`drone_scale` 仅改变显示倍率，不影响位置、轨迹或滤波计算。机体颜色随主题切换，通过 `show_drone: false` 隐藏模型。若要替换模型，`drone_mesh_file` 可指定包含三角面的 PLY；相对路径以显示配置所在目录为基准，顶点应使用 m 并与机体系对齐。空字符串使用内置模型。

修改 `odometry_topic` 时，启动流程会将四旋翼的真值订阅同步重映射。模型也包含在面板录像中。

## 选择轨迹

修改 `simulation.yaml` 中的 `trajectory` 与对应的 `trajectory_` 参数。位置、速度、加速度均使用世界坐标系，单位为 m、s、rad；向量按 x/y/z 排列。

| trajectory | 运动 | 对应参数（均带 `trajectory_` 前缀） |
| --- | --- | --- |
| `hover` | 固定位置 | `origin` |
| `straight` | 匀速直线 | `origin`、`velocity` |
| `acceleration` | 恒加速度 | `origin`、`velocity`、`acceleration` |
| `circle` | 水平圆周 | `origin`（圆心）、`radius`、`angular_speed`、`circle_phase` |
| `helix` | 圆周加匀速升降 | 圆周参数、`vertical_speed` |
| `figure8` | 三维八字 | `origin`、`amplitude`、`frequency`、`phase`；y 频率固定为 x 的两倍 |
| `sinusoid` | 三轴独立正弦 | `origin`、`amplitude`、`frequency`、`phase` |

例如半径 3 m、每 20 秒一圈、以 0.1 m/s 上升的螺旋：

```yaml
    output_dir: ../../../outputs/helix_trial_01
    trajectory: helix
    trajectory_origin: [0.0, 0.0, 2.0]
    trajectory_radius: 3.0
    trajectory_angular_speed: 0.3141592653589793
    trajectory_vertical_speed: 0.1
```

圆周和螺旋从圆周上开始，初始相位由 `trajectory_circle_phase` 指定；负角速度反转方向，负升降速度下降。仿真器从所选轨迹 t=0 的位置初始化。指令包含解析的位置、速度和加速度。

`input_csv` 非空时使用 CSV 替代内置轨迹。表头为 `t,px,py,pz,vx,vy,vz,ax,ay,az`，时间从 0 开始、严格递增并覆盖整个 `duration`；采样之间逐列线性插值。请使用运动学一致的数据。

## 调整数值参数

- `duration`：运行时长，秒；`sample_rate`：轨迹指令频率，Hz，仿真器里程计为 100 Hz。
- `inject_noise`：是否注入观测噪声；`position_noise_std`、`velocity_noise_std` 为位置/速度噪声标准差。关闭噪声时仍保留正的标准差配置，供滤波器使用。
- `motion_models`：可选择 `[cv, ca]` 或加入 `body_velocity`、`pose_kf`。分别采用世界系匀速、恒加速度、恒机体系速度和姿态驱动加速度假设；`pose_kf` 要求 `use_attitude: true`。
- `stay_probability`：默认模型转移矩阵的对角概率；也可通过 `model_transition` 与 `model_initial_probability` 指定转移矩阵和先验。
- `prediction_algorithm`：`pose_kf`（默认）、`kf` 或 `imm`，所有算法通过统一基类创建。
- `prediction_step × prediction_steps`：预测总时域，默认 1 秒。
- `use_attitude`：是否使用姿态观测。本项目引用的仿真器将加速度写在 `twist.angular` 中，保持 `use_angular_velocity: false`。
- `show_viewer`、`record_video`：是否显示窗口、录制视频；`window_width/height` 为初始窗口宽高，必须为正整数，`video_fps` 为 1～120。

预测只使用当前及过去的含噪观测。仿真真值用于显示和误差评估。

## 查看结果

默认写入 `outputs/pose_kf_demo/`，各文件名可在数值配置中修改：

| 输出 | 内容 |
| --- | --- |
| `samples.csv` | 真值、观测、估计、位置标准差、模型概率及误差 |
| `predictions.csv` | 预测时域终点与按目标时间对齐的真值、误差 |
| `metrics.json` | 位置/速度/预测 RMSE、NEES、每轴 2σ 覆盖率 |
| `summary.png` | 离线轨迹、误差、协方差与概率曲线 |
| `simulation.mp4` | Pangolin 完整面板录像 |
| `frames/`、`frame_times.csv` | 原始录像帧与采集时间 |
| `resolved.yaml`、`launch.log` | 本次数值/显示配置快照及运行日志 |

末尾尚未到达目标时间的预测不计入误差；聚合滤波指标排除预热阶段。录像按实际帧时间编码，渲染变慢时仍保留实际播放时长。默认噪声参数是试验起点，NEES 与覆盖率用于检查协方差是否校准。

对已有结果重新生成统计、曲线和视频：

```bash
scripts/run_simulation.sh --config /absolute/path/to/simulation.yaml --finalize-only
# 原来是无图形运行时：
scripts/run_simulation.sh --config /absolute/path/to/simulation.yaml --finalize-only --headless
```

## 统一预测算法接口

所有算法通过 [core/predictor.hpp](core/predictor.hpp) 的 `predictor::Predictor` 基类调用，预测结果统一为三维位置序列，内部状态维度由各算法自行决定。ROS `prediction` 话题仅携带这些预测位置，姿态字段为单位四元数占位。当前估计姿态、协方差和概率保留为可选诊断，供仿真面板与评估使用。

新增算法、输入输出约定与 `PoseKF` 实现的说明见 [统一接口说明](core/README.md)。


## 20261111：Pose-KF 与位置观测 KF 基线

选择 `prediction_algorithm: pose_kf`，并保留 `use_attitude: true`。实现依据本地论文第 VI-A 节式 (19)–(24)：六维状态 `[p, v]`，姿态作为过程模型的外部输入，观测矩阵为 `[I, 0]`。不使用观测速度或仿真真值初始化速度；首帧位置取观测，速度为零，协方差为单位矩阵。后续使用本次姿态输入、实际观测时间间隔做前向 Euler 传播，并做位置观测校正。

ROS 仿真为 Z 轴向上、机体 +Z 为推力方向，因此默认使用 `a = g (R e3 - e3)`；`pose_kf_world_up_sign: -1.0` 对应论文的向下正方向 `a = g (e3 - R e3)`，仅应在输入坐标也相应转换后使用。使用归一化四元数计算旋转，避免论文打印的旋转矩阵条目问题。预测复制当前状态，在整个预测区间保持最后姿态不变；不读取未来姿态。Euler 位置传播不额外添加 `0.5*a*dt²`。

论文式 (23) 打印的 `Gamma` 为 6×1，而 `Q` 为 6×6，乘积维度不一致；式 (24) 增益也未印出逆矩阵。本实现明确采用 `Gamma = diag(1 + dt*B)`、`B = [0, sign*R*e3]` 和 `Q = sigma_q*I6`，用线性方程求解创新协方差的逆作用，并使用 Joseph 协方差校正维持数值稳定性。该约定是对不完整公式的工程解释，不宣称严格复现论文指标。

| 参数 | 默认值 | 含义 |
| --- | --- | --- |
| `pose_kf_process_variance` | 0.01 | 论文 `sigma_q`，每次更新的过程方差系数 |
| `pose_kf_measurement_variance` | 0.1 | 论文 `sigma_r`，位置观测方差，m² |
| `pose_kf_gravity` | 9.81 | 重力大小，m/s² |
| `pose_kf_world_up_sign` | 1.0 | +1 为本仿真 ENU，-1 为论文向下正 |

前两项是方差系数，不是噪声标准差，也不自动等同于注入观测噪声。论文运行于 10 Hz，本仿真里程计为 100 Hz；过程方差按更新注入，改变采样率需重新评估参数。等重力推力假设在大倾角或垂直机动时会产生模型误差。`kf` 采用相同位置观测和协方差设置，关闭姿态加速度输入；IMM 还使用速度观测，因此与 IMM 的对比包含输入信息差异。

Pose-KF 诊断提供位置/速度、对应三维协方差与预测终点协方差；姿态字段透传最后观测。没有姿态误差估计、角速度或模型概率，这些字段保持 NaN/空值。`samples.csv` 追加真值/观测/估计速度和观测四元数，保留前 19 列及原有模型概率索引，便于离线分析。

## 按算法扩展 Pangolin 曲线

`src/visualize/include/predictor_visualization.hpp` 中的 `PredictorVisualization` 为曲线定义基类，提供公共误差与协方差面板。每个子类返回 `DiagnosticPanel`，声明标签、指标索引、平方变换及纵轴上限；查看器统一创建 DataLog/Plotter，三维场景继续共用。新增算法时实现子类并加入查看器的选择分支。

`visualization.yaml` 中 `plot_profile: auto` 根据算法选择：IMM 第三栏为模型概率，Pose-KF/KF 第三栏为速度误差。可指定 `imm`、`pose_kf`、`kf` 覆盖；`velocity_error_plot_max` 控制速度误差上限。位置协方差较大时，将 `covariance_plot_max` 调到如 `0.1`。

## 离线绘图与已有基线比较

仿真照常记录 CSV。以下配置控制运行结束后的 matplotlib-cpp 绘图，`--finalize-only --headless` 可对已有数据重新绘图，无须重跑仿真：

```yaml
    offline_plot: true
    plot_label: Pose-KF
    baseline_samples:
      - ../../../outputs/kf_trial/samples.csv
      - ../../../outputs/imm_trial/samples.csv
    baseline_labels: [KF, IMM]
    comparison_metrics_file: comparison_metrics.json
```

`baseline_samples` 路径相对于数值 YAML 文件，也支持绝对路径和含空格路径；标签与路径一一对应且不能重复。离线图叠加各方法的 XY 轨迹、位置/预测误差、速度误差；协方差面板展示当前算法。绘图按 CSV 列名读取，兼容旧数据和列重排。`offline_plot: false` 跳过绘图与基线比较，保留原始 CSV 和当前运行的 `metrics.json`。

比较结果写入 `comparison_metrics.json`，报告每个数据集的样本数、时长、位置/速度 RMSE 与已评分时域误差。位置/速度指标排除预热，预测指标只取 CSV 中有限值。各运行以自己的 elapsed time 作横轴，指标分别汇总，不做逐样本配对；应使用相同轨迹、时长、噪声参数与预测时域。固定种子仍不能消除 ROS 调度时刻差异。主运行 `metrics.json` 的预测 RMSE 继续以 `predictions.csv` 为准，比较表则使用 `samples.csv` 的 `horizon_error`，两者可能因采样/重采样略有差异。

例如先用 `prediction_algorithm: kf`、新的 `output_dir` 运行基线，再切换为 `pose_kf`、另一个 `output_dir` 并填写基线 CSV 路径。不要把输出目录改成已存在数据的目录来启动新仿真。


## 将 Pose-KF 运动假设加入 IMM

使用 `config/imm_pose.yaml`，或设置：

```yaml
    prediction_algorithm: imm
    motion_models: [cv, ca, pose_kf]
    use_attitude: true
    imm_pose_accel_density: 0.30
```

Pose 假设嵌入 IMM 的公共 15 维误差状态，用滤波姿态计算 `a = sign*g*(R*e3-e3)`，和 CV/CA 共用位置、速度、姿态观测更新及模型概率。它不是独立六维 PoseKF 的输出平均；预测姿态按 IMM 的估计角速度传播。`imm_pose_accel_density` 是此模型未建模加速度的连续噪声密度，默认与 CV 相同；公共观测协方差仍由 `position_noise_std`、`velocity_noise_std`、`attitude_noise_std` 的平方构造。重力和坐标方向沿用 `pose_kf_gravity` 与 `pose_kf_world_up_sign`。

配对实验（9 个条件 × 5 个种子）显示，相对 CV/CA IMM，普通八字、激烈八字及较差速度观测的 1 秒预测 RMSE 分别下降约 4.8%、14.9%、19.6%，但悬停的 2 秒预测退化约 8.3%。保持该模型为可选项，不保证所有运动均改善。完整方法、噪声、消融和复现命令见 [实验报告](../../assets/reports/20261111-imm-pose-experiment.md)。

实验通过生产 C++ 库执行固定观测 CSV 回放，完全共享带噪位置/速度/姿态和评分时间戳。运行 `PYTHONNOUSERSITE=1 /usr/bin/python3 scripts/experiment_imm_pose.py --output outputs/new_experiment`，选择新的输出目录；输出原始观测、逐起点评分、每种子指标、配置和比较图。脚本需要系统 NumPy、SciPy 和 Matplotlib；`--analyze-only` 可重绘已有结果。


## 记录 Pose-KF 的推力偏差 w

论文的 w 表示单位质量推力相对重力的偏差，单位 m/s²；当前生产实现没有 w 状态或 w 随机采样，均值传播采用 w=0。为检查机动时的假设，新增独立诊断脚本：

```bash
PYTHONNOUSERSITE=1 /usr/bin/python3 scripts/experiment_pose_w.py --output outputs/pose_w_new
```

脚本以 50 Hz 记录六个条件的 40 秒数据，并调用生产 PoseKF 回放。输出真值反推的等效 w、从速度观测得到的原始/窗口诊断量、倾角、单位质量推力、加速度残差及滤波状态；这些诊断量未反馈进滤波器。通过 `--plot-only` 重绘已有目录。脚本需要系统 NumPy/SciPy/Matplotlib，C++ 工具为 `build/predictor/pose_kf_replay`。

本次激烈八字中 w 约为 -0.140～1.428 m/s²，均值约 0.691，具有明显时间相关性；垂直机动约为 ±2 m/s²。均值取零不能表达这部分持续机动，单个标量推力修正也不能消除姿态方向误差。完整推导、数据字段和限制见 [w 诊断实验报告](../../assets/reports/20261111-pose-w-experiment.md)。

## 学习预测器

学习实现统一位于 [learning](learning/README.md)，通过相同的 `Predictor` 工厂选择。
`prediction_algorithm` 可选 `hybrid`、`gru`、`gru_position`、`limm`、`learned_ca`；
使用对应的 `config/hybrid.yaml`、`config/gru.yaml`、`config/limm.yaml`、`config/learned_ca.yaml` 启动。
先 `colcon build --packages-select predictor prediction_visualize --symlink-install`，
然后在工作区根目录执行 `scripts/run_simulation.sh --config src/predictor/config/hybrid.yaml`。
配置权重和 Python 解释器后，无需单独启动学习节点。
未来位置接口仍严格返回指定数量 XYZ；新增 `ready()` 表示本次更新是否已完成预热且产生新预测。
学习模型无状态估计/协方差时保留 NaN，窗口只显示其轨迹和预测误差。

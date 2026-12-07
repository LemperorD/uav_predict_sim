# 无人机轨迹预测仿真

以历史含噪位姿为输入，比较四种传统方法、三种纯学习方法，以及动力学前推加高斯过程修正。全部预测器在 C++ 运行。Python 放在独立的训练目录。

- [C++ 预测器与 ROS 仿真](src/predictor/README.md)
- [离线数据、训练和模型导出](src/predictor/training/README.md)
- [统一评测协议](assets/docs/baseline_protocol.md)
- [项目与论文阅读门户](index.html)

## 快速运行

依赖 ROS 2 Humble、Eigen、Sophus、C++ 编译器及现有仿真工作空间。LIMM 和 GRU 另外需要 CPU LibTorch。

```bash
scripts/colconBuild.sh
scripts/run_simulation.sh --headless --output-dir outputs/pose_kf_run
```

默认运行 Pose-KF。传统方法可在 [simulation.yaml](src/predictor/config/simulation.yaml) 中选择。四项学习方法的模型路径见各自 YAML。数据、权重和评测输出默认放在本地 `outputs/`。

## PX4 SITL 与 Gazebo Sim

使用预先编译的 [PX4 `gz_x500` SITL](https://docs.px4.io/v1.18/en/sim_gazebo_gz/index)、Gazebo Harmonic 和 Python 的 `gz.transport13`、`gz.msgs10`、`pymavlink`。评测需要 NumPy、SciPy、PyYAML 和已编译的 `predictor_replay`。如需运行 LIMM 和 GRU，请启用 LibTorch。

```bash
PX4_DIR="$HOME/PX4-Autopilot"
RUN="outputs/px4_gazebo_$(date +%Y%m%d_%H%M%S)"
for family in circle figure8 reversal; do
  for level in nominal high; do
    /usr/bin/python3 scripts/record_px4_gazebo.py --px4-dir "$PX4_DIR" \
      --family "$family" --level "$level" --output "$RUN/${family}_${level}" || exit
  done
done
/usr/bin/python3 scripts/benchmark_px4_gazebo.py --recordings "$RUN" --output "$RUN/evaluation"
```

每次启动独立的无界面 x500，由 PX4 跟踪位置指令。评分真值取自 Gazebo 的 ENU 位姿流。评测在机动段按 50 Hz 重采样，每条飞行加三份固定种子的位姿噪声，然后在同一批 3 秒历史窗口上比较未来 0.5、1、2 秒的 ADE 和 FDE。默认评测 CV、CA、Pose-KF、原动力学和改进动力学。加 `--models /path/to/models` 可用现有的 `gpr.gp`、`dynamics_gp.gp`、`refined_gp.gp`、`limm.pt`、`gru.pt` 做跨环境测试。加 `--short-replay /path/to/replay_short` 可沿用上次试验编译的短窗回放器，并评分短窗角速度分支及其与改进 GP 的位置融合。

各飞行目录保存 Gazebo 位姿真值、PX4 日志和运行参数。评测目录保存 `comparison.csv`、`per_flight.csv`、输入及预测 NPZ 和记录权重校验值的 `provenance.json`。

## 项目目录

| 目录 | 用途 |
| --- | --- |
| `src/predictor/src`、`include/predictor` | C++ 模型与 ROS 入口 |
| `src/predictor/training` | Python 数据准备、训练、导出、调用原生评测 |
| `src/predictor/tools` | C++ 离线回放 |
| `src/predictor/visualize` | 仿真显示与离线绘图 |
| `assets/docs`、`assets/paper` | 方法文档、参考文献 |

更新门户时运行 `python3 scripts/build_project_portal.py`。

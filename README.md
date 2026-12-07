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

## 项目目录

| 目录 | 用途 |
| --- | --- |
| `src/predictor/src`、`include/predictor` | C++ 模型与 ROS 入口 |
| `src/predictor/training` | Python 数据准备、训练、导出、调用原生评测 |
| `src/predictor/tools` | C++ 离线回放 |
| `src/predictor/visualize` | 仿真显示与离线绘图 |
| `assets/docs`、`assets/paper` | 方法文档、参考文献 |

更新门户时运行 `python3 scripts/build_project_portal.py`。

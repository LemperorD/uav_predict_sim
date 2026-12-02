# 无人机轨迹预测数值仿真

当前视觉位姿输入的方法筛选与精度对比见[视觉位姿预测方法与差分精度](assets/docs/视觉位姿预测方法与差分精度.md)。需要外部速度观测的原IMM配置不属于直接接入方案；历史实验与配置仅供追溯。

生成运动轨迹，通过引用的运动学仿真器输出里程计，加入观测噪声后执行 Pose-KF / KF / IMM / 混合学习 / 纯学习轨迹预测，并通过 Pangolin 实时显示轨迹与误差曲线。

- [离线 HTML：所有预测器原理与 API](assets/docs/predictors.html)
- [编译、运行与结果说明](src/predictor/README.md)
- [数值仿真配置](src/predictor/config/simulation.yaml)
- [Pangolin 显示配置](src/predictor/config/visualization.yaml)
- [LSTM / Transformer 因果微分与稳定性实验](src/predictor/learning/DIFFERENTIATION_README.md)
- [比推力、比力矩在线估计与动力学预测](src/predictor/learning/DYNAMICS_README.md)
- [位姿观测与动力学融合的混合预测](src/predictor/learning/HYBRID_README.md)
- [Transformer-LSTM / LIMM 论文复现、训练和推理](src/predictor/learning/README.md)

在工作区完成编译后执行 `scripts/run_simulation.sh`。每轮运行前，在数值配置中设置新的 `output_dir`。

学习预测器归入 `src/predictor/learning`，与其他方法共用启动、Pangolin、CSV 和指标输出：

```bash
scripts/run_simulation.sh --config src/predictor/config/hybrid.yaml  # 混合学习
scripts/run_simulation.sh --config src/predictor/config/gru.yaml     # 纯学习
scripts/run_simulation.sh --config src/predictor/config/limm.yaml
scripts/run_simulation.sh --config src/predictor/config/learned_ca.yaml
```

首次使用按[学习依赖与权重配置](src/predictor/learning/README.md)准备环境；示例权重来自已有实验，不随仓库分发。
配置 `learning_python`、`learning_checkpoint` 和新的 `output_dir`；无窗口运行加 `--headless`。

可用 `--output-dir outputs/my_new_run` 指定新一轮输出，无需编辑 YAML。

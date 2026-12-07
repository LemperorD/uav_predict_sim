# Python 离线训练

Python 负责生成或读取飞行数据、训练、导出，并调用 C++ 回放做评测。部署时 LIMM 和 GRU 由 LibTorch 执行导出的 TorchScript，两项 GP 由 Eigen 计算核函数与后验。

```bash
python3 -m venv .venv-training
.venv-training/bin/pip install -r src/predictor/training/requirements.txt
export PYTHONPATH="$PWD/src/predictor/training"
export OPENBLAS_NUM_THREADS=1
```

先按 [C++ 部署说明](../README.md)构建 `predictor`。离线回放使用 `build/predictor/predictor_replay`。数据生成、GP 训练和位姿评测通过 `build/predictor/libpredictor_so3.so` 调用同一套 Sophus 映射。使用自定义构建目录时，可将 `PREDICTOR_SO3_LIBRARY` 设为该共享库的绝对路径。

应使用 ABI 兼容的 CPU LibTorch 和导出模型的 PyTorch。默认是 3 秒历史、0.1 秒输出间隔和 2 秒预测。

```bash
.venv-training/bin/python -m uav_training generate --data outputs/data
.venv-training/bin/python -m uav_training train limm --data outputs/data --output outputs/models/limm.pt
.venv-training/bin/python -m uav_training train gru --data outputs/data --output outputs/models/gru.pt
.venv-training/bin/python -m uav_training train gpr --data outputs/data --output outputs/models/gpr.gp
.venv-training/bin/python -m uav_training train dynamics_gp --data outputs/data --output outputs/models/dynamics_gp.gp
.venv-training/bin/python -m uav_training benchmark --data outputs/data --models outputs/models
```

- **LIMM**保留 P/V/A 三路 Transformer-LSTM 和可训练的内部交互融合，两阶段训练。它是论文方法的低采样时域适配。
- **GRU**用仅访问历史位置的二次拟合生成速度序列，预测未来速度变化并积分到位置。它是适配当前观测协议的 VECTOR 风格方法。
- **两项 GPR**由 C++ 回放生成特征。对选定的训练样本使用共享 RBF 核和六轴输出协方差，通过高斯边际似然选择长度尺度与残差噪声大小。默认最多 768 行参与精确 Cholesky，预算可用 `--max-samples` 调整。模型文件写入标准化参数、训练点、后验系数和三角因子。
- **基准评测**对独立的 test 与 ood 飞行调用 C++ 执行全部八种方法，可用 `--methods` 缩小范围。统计对同一真值飞行的相关窗口等权归到该飞行，再对飞行取宏平均。

生成器输出 train、val、test、ood 四个目录，每个 NPZ 对应一条飞行，包含 `t`、`pose`、`truth` 和 `rotation`。历史向模型传含噪位姿。未来真值用于监督和评分。产生的模型文件默认拒绝覆盖。

## 录制、训练和泛化评测

```bash
src/predictor/training/run_experiment.sh all outputs/new_experiment
```

也可以按 `record`、`train`、`evaluate` 分阶段运行，每次使用相同输出目录。`record` 将 100 Hz 仿真轨迹和 50 Hz 含噪位姿保存为 NPZ。`train` 读取已录制数据并行训练四种模型，日志写入 `logs/`。`evaluate` 在 C++ 回放中统一评分，并保留各方法的逐点预测、逐飞行指标和配对区间。

默认数据划分为 36 条训练飞行、12 条验证飞行，四个测试条件各 24 条独立飞行。测试条件分别是同分布、频率与外扰偏移、未见螺旋与折返、观测噪声加倍。每条测试飞行录制三种噪声实现。训练脚本可通过 `PYTHON_BIN`、`PREDICTOR_REPLAY`、`EPOCHS`、`GP_SAMPLES`、`DATA_SEED` 和 `MODEL_SEED` 覆盖默认值。更换训练参数时使用新的模型输出目录。

`evaluation/<split>/reference.npz` 用源文件名和预测起点时间标识每个窗口。各方法的 NPZ 和参考文件共享窗口与时域顺序。两种 GP 附带四元数和逐点位姿协方差。`metrics.json` 是汇总表，`details.json` 包含逐飞行、逐机动及逐时距结果。配对区间按独立飞行重采样，重复噪声版本作为同一飞行的观测。

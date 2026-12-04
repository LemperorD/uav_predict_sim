# Python 离线训练

Python 负责生成或读取飞行数据、训练、导出，并调用 C++ 回放做评测。部署时 LIMM 和 GRU 由 LibTorch 执行导出的 TorchScript，两项 GP 由 Eigen 计算核函数与后验。

```bash
python3 -m venv .venv-training
.venv-training/bin/pip install -r src/predictor/training/requirements.txt
export PYTHONPATH="$PWD/src/predictor/training"
export OPENBLAS_NUM_THREADS=1
```

先按 [C++ 部署说明](../README.md)构建 `build/predictor/predictor_replay`。应使用 ABI 兼容的 CPU LibTorch 和导出模型的 PyTorch。默认是 3 秒历史、0.1 秒输出间隔和 2 秒预测。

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

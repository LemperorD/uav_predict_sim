# 差分 Transformer-LSTM 与 LIMM 复现

本目录属于 `src/predictor`，实现学习类预测器及训练工具。算法本身不依赖 ROS；统一仿真通过 `LearnedPredictor` 调用本目录的 Python worker。
实现 Tang 等人在 TR-C 174 (2025) 105115 中提出的三路差分预测与学习式 IMM。
[原论文](../../../assets/paper/1-s2.0-S0968090X25001196-main.pdf)；
[实现计划与公式映射](../../../assets/plan/20261111-limm.md)；
[已执行实验报告](../../../assets/reports/20261111-limm-experiment.md)。

已完成算法、两阶段训练、评估、权重重载、仿真 CSV 回放和 ROS 在线位置输入适配。
仓库没有作者的 MavicAir2/Payload 等17组原始数据或权重，**尚未复现论文表2/3的数值结果**。
随附合成数据生成器仅用于检验实现，不作为论文性能证据。

## 安装

在工作区根目录执行，使用独立环境避免影响 ROS 的系统 NumPy：

```bash
uv venv .venv-limm --python /usr/bin/python3
uv pip install --python .venv-limm/bin/python -r src/predictor/learning/requirements-cpu.txt
uv pip install --python .venv-limm/bin/python --no-build-isolation --no-deps -e src/predictor/learning
.venv-limm/bin/uav-limm --help
.venv-limm/bin/python -m pytest src/predictor/learning/tests -q
```

没有 uv 时可用 `python3 -m venv` 和环境内的 pip。CPU 锁定文件记录本次验证版本；
GPU 环境请先按 [PyTorch 官方安装说明](https://pytorch.org/get-started/locally/) 安装适合驱动的版本，
再 `pip install -e 'src/predictor/learning[test]'`。代码只调用官方 Transformer/LSTM/LSTMCell 等基础算子，
没有复制其他仓库的模型实现。PyTorch 是外部依赖，其许可证由该项目维护。

## 快速运行已验证的小实验

以下输出目录必须不存在，程序拒绝覆盖已有实验。数据包含6条训练、2条验证、3条测试飞行；
测试飞行使用不同频率范围，随机种子42。每条120个1 Hz点，历史40点、预测20点。

```bash
.venv-limm/bin/uav-limm generate --output outputs/limm_data --samples 120
.venv-limm/bin/uav-limm train \
  --data outputs/limm_data --output outputs/limm_run \
  --config src/predictor/learning/configs/paper.json --hidden 32 --feedforward 128 \
  --upstream-epochs 5 --fusion-epochs 8 --batch-size 64
.venv-limm/bin/uav-limm evaluate \
  --checkpoint outputs/limm_run/model.pt --data outputs/limm_data/test \
  --output outputs/limm_run/evaluation.json
.venv-limm/bin/uav-limm predict \
  --checkpoint outputs/limm_run/model.pt --data outputs/limm_data/test \
  --output outputs/limm_run/predictions.csv
PYTHONNOUSERSITE=1 /usr/bin/python3 scripts/plot_limm.py \
  --run outputs/limm_run --output outputs/limm_run/diagnostics.png
```

输出 `model.pt` 包含架构、完整权重、训练集拟合的尺度和来源 SHA256。
`upstream_best.pt` / `fusion_best.pt` 是各阶段验证集最佳 state_dict；CLI 推理使用 `model.pt`。
`training.json` 保存配置、版本、种子、样本数、训练和验证损失；`metrics.json` 保存
P/V/A/LIMM/CV/CA 在相同测试窗口上的 ADE、FDE、逐步DE与终点三轴MAE/RMSE（米）。
`predictions.csv` 保存飞行标识、预测起点/目标时间、世界坐标预测/真值和欧氏误差。
目前命令行不支持中断后恢复优化器状态；`model.pt` 用于恢复推理。

`--backbone transformer_lstm` 是论文改进结构；`transformer` 去掉输出LSTM；
`lstm` 使用论文的 LSTM_F 基线。其他参数可通过 JSON 或 CLI 修改，CLI 优先。
不要将小实验的5/8轮误解为作者训练轮数：论文未报告该值。

## 自己的数据与现有仿真

每个 CSV 只能包含一条连续飞行，单位是米和秒，共用右手世界坐标系。
支持以下两种列名：

```text
t,px,py,pz
t,measurement_x,measurement_y,measurement_z,truth_x,truth_y,truth_z
```

第二种直接兼容现有仿真的 `samples.csv`，输入只取 measurement，truth 只作训练/评估标签。
第一种从位置序列自身构造未来标签。GPS 经纬度需先转换到当地 Cartesian 坐标，不能把度当米输入。
API `resample_csv(columns=..., target_columns=...)` 支持其他列名。
数据按 `dt` 线性重采样，每条飞行的首个观测点作为坐标原点；默认拒绝超过 `2*dt` 的缺测区间，
请先分段。离线插值可能用到采样时刻右侧的已记录点，属于离线数据预处理；在线节点不做该插值。

训练数据可组织为 `data/train/*.csv`、`data/val/*.csv`、`data/test/*.csv`，三者必须为独立飞行，
推荐按整条飞行时间顺序分配7:1:2，符合论文流程。也可以 `--data flight1.csv flight2.csv`，
程序会在每条飞行内部按时间切分7:1:2，随后生成窗口，避免重叠窗口跨划分泄漏。
这两种划分方法不同，正式对比论文时应使用前者，并记录飞行划分。
所有训练尺度仅从训练部分观测拟合，验证和测试只复用这些尺度及各自历史范围。

注意 `train` 自动/显式划分，而 `evaluate` / `predict` 使用传入文件的**全部**窗口，
请只传测试数据。评估程序不会自动排除训练文件。
默认40点历史+20点未来，在1 Hz下每个划分/飞行至少需要60点。现有默认30秒仿真太短，
请延长记录或重新训练更短历史/不同dt的模型。改变时间步会改变训练任务，不能只在推理时改参数。

## 统一可视化仿真

与其他预测器使用同一个入口，无需另开学习 ROS 节点：

```bash
scripts/run_simulation.sh --config src/predictor/config/limm.yaml
scripts/run_simulation.sh --config src/predictor/config/hybrid.yaml
scripts/run_simulation.sh --config src/predictor/config/gru.yaml
scripts/run_simulation.sh --config src/predictor/config/learned_ca.yaml
```

配置中的 `learning_python` 指向已安装 PyTorch 的解释器，`learning_checkpoint` 指向训练权重，
路径相对 YAML 文件；示例引用本工作区已有实验，权重不随 Git 分发。
使用自己的权重时必须同时修改时间步、预测长度和仿真时长。每次运行使用新的 `output_dir`，或传 `--output-dir outputs/my_new_run`。
加 `--headless` 可关闭窗口和录像，仍生成 CSV、指标和图片。

- `limm`：位置历史输入；LSTM / Transformer / Transformer-LSTM 架构由权重决定。
- `hybrid`：位姿历史输入，学习控制代理量并积分动力学。
- `gru` / `gru_position`：纯学习未来位置；分别加载对应 kind 的权重。
- `learned_ca`：加载 LSTM / Transformer 差分权重，以估计的速度、加速度做恒加速度外推；不是直接学习未来位置。

`limm` / `hybrid` / `gru` 的 `prediction_step` 必须等于训练 dt，
`prediction_steps` 不得超过训练 horizon。预热时间为 `(history-1)*dt`（LIMM 为 observation），
仿真还需留足预测区间才能评分。时间步或模型种类不匹配会直接报错。
学习采样点之间和预热期间不生成伪造预测；未提供的状态、协方差、模式概率写 NaN，汇总为 null。
Pangolin 的 `/prediction`、`predictions.csv`、`metrics.json` 均对应当前选择的学习模型。
当前统一 CSV 与传统方法一样评分预测终点，而非所有预测步。

Python worker 与 C++ 通过同步本地通道传递时间戳、含噪位置和姿态，不传真值或速度。
若推理慢于实时频率，应降低采样率或使用较小模型，并检查观测间隔；缺测会重新预热。
原有 `uav_limm.ros_node` / `uav_hybrid.ros_node` 保留用于独立 ROS 集成，统一仿真不使用它们。

## 算法细节和复现假设

| 论文部分 | 本实现 |
| --- | --- |
| §3.2 / Eq.(1) | 历史P/V/A长度40/39/38；独立预测20步；V累积积分、A二阶离散积分 |
| Fig.3 / §5.1 | 3层Transformer编码/解码，历史末20点+20零占位，因果mask；解码输出接LSTM再线性投影，整段预测 |
| Eq.(2)-(10) | 完整IMM交互、滤波、Gaussian似然、模式更新、均值/协方差组合，未省略交互 |
| Fig.4 / Eq.(11)-(12) | 2层历史LSTM；每个模式各自fx/fQ/fR LSTMCell，以末端编码h/c初始化；P预测省略F/Jacobian |
| §4.2(c) | logits[Tpred,3,3]逐行softmax，跨样本共享、随预测步变化 |
| Eq.(13)-(15) | 训练MaxAbs+1.5IQR；只有历史超界的轴才按该历史范围重缩放 |
| §5.1(c) | AdamW、lr .001、weight_decay .001、默认batch128，每6000优化步lr乘.9 |
| §5.3 | 融合三路转换后的未来速度，归一化速度MSE训练，最终积分回物理位置 |

以下细节论文没有完整说明，属于本实现的明确选择：隐藏64、4头、FFN256、dropout .1，
正弦位置编码、因果decoder mask、输出LSTM1层、LIMM历史编码输入为按时间对齐的归一化P/V/A共9维，
各模式统一3维速度状态、初始均匀模式概率、初始协方差可训练、上游预训练后冻结、梯度裁剪10、
验证集最佳权重和默认patience10。训练/验证归一化都仅根据历史决定动态范围。
LIMM状态统一使用历史速度范围缩放，避免直接混合不同量纲的P/V/A。
这里没有把论文的时序共享参数替换成额外条件化转移网络。

Q/R头输出6维Cholesky因子，softplus对角与小正则保证正定；通过Cholesky solve求增益和
log Gaussian似然，使用Joseph形式更新P，避免显式逆和直接概率下溢。这些数值稳定性处理
与论文简单协方差更新在精确算术下等价，但不是作者公布的实现。
浮点舍入、不同PyTorch内核/设备可能产生微小差异；种子和CPU单线程设置便于重复实验。
官方接口参考：[Transformer](https://docs.pytorch.org/docs/stable/generated/torch.nn.Transformer.html)、
[LSTMCell](https://docs.pytorch.org/docs/stable/generated/torch.nn.LSTMCell.html)、
[cholesky_solve](https://docs.pytorch.org/docs/stable/generated/torch.cholesky_solve.html)。

本目录的 `backbones.py` 不依赖数据、归一化或LIMM，可单独复用；整个 `src/predictor/learning/` 复制后
可独立 `pip install -e .`。暂不建立额外远端仓库，避免主项目依赖未发布的子模块。

## 位姿与动力学融合

新增独立 `uav_hybrid` 模块，输入含噪位置和四元数，使用隐含控制预测与可微动力学积分。
详见[混合预测使用说明](HYBRID_README.md)和[实验报告](../../../assets/reports/20261119-hybrid-pose-experiment.md)。

## 2026-12-02 统一baseline重训

新增九项baseline与Hybrid内部参考的[统一benchmark](BENCHMARK_README.md)，包含纯位置IMM、Velocity-GRU、C++ Pose-KF有限历史回放、统一全时域评分和独立飞行聚类统计。该入口使用新的3秒历史/2秒预测协议；旧演示权重不用于新主表。中英文综述及本周阅读安排从仓库根README进入。

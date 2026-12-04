# 学习式因果微分：LSTM / Transformer

当前视觉位姿输入的方法筛选与精度对比见[视觉位姿预测方法与差分精度](../../../assets/docs/视觉位姿预测方法与差分精度.md)。需要外部速度观测的原IMM配置不属于直接接入方案；历史实验与配置仅供追溯。

用过去位姿窗口估计**当前**速度、加速度、机体系角速度、角加速度。模块是差分前端，可替换噪声很大的直接差分；未来控制变化仍需单独建模。

[完整实验与限制](../../../assets/reports/20261201-neural-differentiation-experiment.md)；[预测器原理与 API](../../../index.html#file=assets%2Fdocs%2Fpredictors.html)。

## 方法

- 输入51帧、50Hz位姿，历史跨度1秒；位置相对最后观测平移并除以5米，姿态使用 `Log(R_lastᵀ R_i)`，共6维。只访问截至当前已到达观测。
- 窗口末端三次多项式拟合提供18维跳连基线：平滑位置修正、局部姿态修正、v、a、omega、alpha，每项三维。
- 对拟合的旋转曲线作小步导数，得到 `omega=vee(RᵀR_dot)`、`alpha=vee(R_dotᵀR_dot+RᵀR_ddot)`，避免将大旋转的切空间二阶导数直接误认为角加速度。小步发生在已拟合函数上，不读取未来观测。
- LSTM最后隐藏状态或Transformer最后token，与归一化多项式基线一起进入回归头，输出基线修正。输出头零初始化，初始模型等于多项式基线。
- Transformer使用完整**历史窗口**内自注意力，没有未来token；因此不要求在这个末端估计任务中对窗口内作三角遮罩。不是双向读取未来观测，也不是循环网络。
- 监督目标为当前真值状态；固定物理尺度 `[p:1, theta:.15, v:3, a:4, omega:1, alpha:2]`，不拟合测试集尺度。

这里的“神经微分”是从含噪观测学习导数估计，不是自动微分，也不是把神经网络平滑后再做不受控二阶差分。它依赖训练轨迹与噪声先验，没有任意轨迹上的无偏保证。

## API

```python
from uav_differentiation import Config, NeuralDifferentiator, StreamingDifferentiator

stream = StreamingDifferentiator.from_checkpoint('outputs/diff_run/TRANSFORMER_11.pt')
sampled = stream.update(timestamp, xyz, wxyz)
if sampled and stream.ready:
    state = stream.estimate()
    # timestamp, position[3], quaternion[4], velocity[3], acceleration[3],
    # omega[3], angular_acceleration[3], specific_thrust,
    # perpendicular_force_residual[3]
```

坐标采用世界Z向上、机体到世界四元数wxyz。v/a在世界系，omega/alpha在当前估计机体系。
`update` 对高频输入取每个dt格点后的第一条到达观测；默认允许20%dt迟到，超限清空历史重新预热。非有限输入、零四元数、非递增时间戳报错。`reset()`清空历史。`estimate()`不修改在线状态。

`Config()`库默认hidden=48、layers=2；本次实验CLI采用hidden=32、layers=1。配置随checkpoint保存，加载时自动恢复。

底层API：

```python
from uav_differentiation.model import encode_window, decode_estimate, save_model, load_model
features, baseline = encode_window(observed_poses, config) # [H,7] -> [H,6], [18]
values = model(features_tensor, baseline_tensor)           # [B,H,6],[B,18] -> [B,18]
state = decode_estimate(observed_poses, values_numpy)      # NumPy末端状态
model, payload = load_model(checkpoint)
```

比推力为 `(a+g e3)·R e3` 的**未限幅投影**；同时输出垂直于推力轴的残差以暴露不一致。网络不保证非负推力或完整动力学一致性。
未知惯量时输出alpha，不能宣称恢复真实物理力矩；给定惯量比后可计算条件比力矩 `mu=alpha+J⁻¹(omega×J omega)`。

## 复现实验

在工作区根目录运行；输出目录必须不存在。

```bash
export PYTHONPATH="$PWD/src/predictor/learning${PYTHONPATH:+:$PYTHONPATH}"
OPENBLAS_NUM_THREADS=1 .venv-limm/bin/python -m uav_differentiation.experiment generate \
  --data outputs/my_diff_data
OPENBLAS_NUM_THREADS=1 .venv-limm/bin/python -m uav_differentiation.experiment run \
  --data outputs/my_diff_data --output outputs/my_diff_run --epochs 60 --seeds 11 22 33
```

生成32/8/8/8条train/val/test/ood独立飞行，每条20秒、50Hz。位置由独立随机谐波、漂移构成；姿态由加速度与推力方向构造，位置和姿态在无阻力条件下力对齐。三轴导数、位置/姿态噪声、偏航参数独立生成。训练频率.2–1.2rad/s，OOD频率1.4–2.0rad/s；悬停/直线不作频移。

位置p/v/a解析计算；真值旋转导数在解析生成器上以.001秒中心步计算，测试检查缩步收敛。这仅用于**生成监督标签**，不提供给推理输入。

按整条飞行划分再构造窗口；源文件与清单逐一核对SHA256，并拒绝重复内容。训练窗口步长5、评估步长1；正式评分统一从3秒开始。
网络AdamW(lr=.002,weight_decay=.001)，batch128、梯度裁剪5、最多60轮，验证集10轮无改善早停，恢复最低验证损失权重。没有优化器中断续训。

对照：原始后向差分、51帧三次末端多项式、验证集选窗/阶数的末端多项式、原动力学EKF、同监督标签的线性岭回归。多项式候选31/51/81/101帧、2/3阶；本次选中81帧二次，历史1.6秒，比网络历史更长，结果需结合滞后比较。线性岭回归用同一51帧特征和多项式基线，正则强度只在验证集选择。

下游1秒预测使用共同平滑p/R，只替换当前导数；积分时保持比推力与等效角加速度，推力限于[0,3g]。该实验隔离差分前端作用，没有训练未来控制模型，也没有改写原来的在线RLS。

`--reuse-checkpoints outputs/previous_run` 可跳过训练复用权重；严格核对模型配置和训练/验证文件哈希，仅重新评分，不恢复优化器。

输出包括各模型权重、linear.npz、结果JSON、逐窗口预测NPZ与原始数据清单/代码/权重SHA256。完整训练数据与权重按仓库规则留在outputs，不提交大批二进制实验产物。

## 导出自己的位姿差分数据

输入与现有`samples.csv`兼容，必要列为 `t,measurement_x/y/z,measurement_qw/qx/qy/qz`，其中斜线代表各轴单独列。忽略速度和truth列。

```bash
OPENBLAS_NUM_THREADS=1 .venv-limm/bin/python -m uav_differentiation.replay \
  --checkpoint outputs/my_diff_run/TRANSFORMER_11.pt \
  --samples outputs/your_sim/samples.csv --output outputs/my_derivatives
# 可选 --inertia-ratio 1 1.15 1.8
```

输出`derivatives.csv`含当前平滑位姿、v/a/omega/alpha、比推力、旋转输入和垂直力残差；`metadata.json`含输入来源、采样间隔、权重哈希及旋转输入类型。
采样间隔/抖动不匹配可能频繁重新预热；没有完整窗口时报错，不用未来插值补历史。

## 图表和验证

```bash
PYTHONNOUSERSITE=1 MPLCONFIGDIR=/tmp/diff_plot /usr/bin/python3 scripts/plot_differentiation.py \
  --run outputs/my_diff_run --data outputs/my_diff_data --output outputs/my_diff_run/analysis.png
OPENBLAS_NUM_THREADS=1 .venv-limm/bin/python -m pytest src/predictor/learning/tests -q
python3 scripts/build_predictor_docs.py
```

不能单看“平滑”。至少同时检查导数RMSE、误差增量RMS、延迟诊断、动态幅值比及下游预测。当前实验中神经网络存在幅值压缩，EKF平移加速度仍更准；高频角运动和下游预测有所改善。详见报告。

# 已知尺度下的位姿混合驱动预测

## 问题与可观测性

观测为过去的米制位置 p 和机体到世界四元数 q；采用世界 Z 向上、机体 +Z 推力方向。
已知几何尺度不等于已知质量、惯量、推力系数，更不等于已知未来控制输入。
仅靠位姿不能唯一预测未来，应学习条件均值，后续可扩展多模态分布。
不把 `twist.angular` 当角速度：当前 fake_drone 在其中放的是加速度。

采用质量归一化推力 c=T/m：

```
a = c R e3 - g e3 + r
p_next = p + dt v + .5 dt² a
v_next = v + dt a
R_next = R Exp(dt omega)
```

位置历史的最小二乘二次拟合提供 p0/v0/a0；当前姿态及 a0 提供 c0。
GRU 编码过去相对位置和姿态旋转矩阵前两列，预测未来 c、机体 omega 和有界世界系残差 r。
推力限制 [0, 2.5g]、各角速度分量限制 ±2rad/s、各残差分量限制 ±2m/s²；
这些是可配置的实验先验，不是由几何尺度推导的真实性能界限。
逐步积分从结构上保证 p/v 连贯和旋转合法；残差惩罚与加速度差分惩罚是软约束。
预测时不读未来位姿、速度、加速度或控制量；未来真值只作训练标签/评估。

## 文献与选择（2026-11-19 检索）

1. Bauersfeld et al., **NeuroBEM: Hybrid Aerodynamic Quadrotor Model**, RSS 2021.
   https://arxiv.org/abs/2106.08015 / https://doi.org/10.15607/RSS.2021.XVII.042
   物理气动模型加神经残差。原任务是给定状态/电机输入的动力学建模，不能直接声称解决未知控制的外部目标预测。
   作者数据/代码说明：https://rpg.ifi.uzh.ch/neuro_bem/Readme.html ，需要转速等额外传感量。
2. Gu, Primatesta, Rizzo, **Physics-informed Neural Network for Quadrotor Dynamical Modeling**, RAS 171 (2024), 104569.
   https://doi.org/10.1016/j.robot.2023.104569
   把动量定律放进学习偏置；包含 AirSim 风/地效实验，数据按需提供。
3. Serrano et al., **Physics-Informed Neural Network for Multirotor Slung Load Systems Modeling**, 2024.
   https://arxiv.org/abs/2405.09428 / https://github.com/GilSerrano/pinn-air
   LSTM 编解码、离散动力学损失、松弛变量。论文预测使用未来控制，且含吊载；这里借鉴积分与残差正则，不复现其任务/指标。
4. Islam et al., **Physics-guided residual learning for phase-aware UAV trajectory prediction in urban environments**, Scientific Reports 16, 27073 (2026).
   https://doi.org/10.1038/s41598-026-67222-5
   与目标任务最接近：物理轨迹加 LSTM 残差，含速度/加速度/jerk 可行性正则。
   当前实现借鉴方法族，不声称逐公式复现其阶段感知控制器、架构或原始测试结果。

## 本轮交付与实验协议

- 独立 PyTorch 模块，复用 learning 环境；统一 CSV 为现有 samples.csv 列名。
- 按整条飞行分 train/val/test；生成器使用现有仿真同族解析轨迹和相同姿态构造。
- CV、CA、等重力姿态、历史推力姿态、纯 GRU、混合 GRU、无残差正则消融；相同历史/预测起点。
- 报告 ADE/FDE、逐步误差和飞行等权指标；多种训练种子、独立测试飞行和更高频 OOD 测试。
- 运行实际 ROS 仿真 CSV 回放；添加独立位姿观测话题与 Python ROS 预测接口。
- 小批中文 Git 提交：方案；模型/数据；实验；ROS适配/验证；报告。

现有仿真为运动学模型，姿态直接由参考加速度构造，天然比真实视觉观测信息更强；
只能证明该体系下的方法可行性。完整论文数值复现需原数据、控制输入及动力学仿真，另行开展。


## 执行结果与协议更新

已完成，见[正式报告](../reports/20261119-hybrid-pose-experiment.md)。实际联调发现偏航应遵循
`kinematic_source` 的 `atan2(vy,vx)`，正式生成器已对齐。正式实验采用默认噪声 .15m/.05rad，
120轮上限、15轮验证早停；实际ROS采样容差为20%dt。增加位置GRU消融。
与相同位姿输入的GRU比较，当前Hybrid精度更低，未复现论文宣称的优越性。
已完成独立ROS预测话题与严格DDS输入重放，尚未加入C++工厂或Pangolin算法选择。

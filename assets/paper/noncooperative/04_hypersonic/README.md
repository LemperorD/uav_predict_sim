# 高超声速目标：机动模式、物理融合与稀疏观测

[返回门户题录](../../../../index.html#file=assets%2Fpaper%2FREADING_LIST.html)

## Zhang2022HGV — Motion State Recognition and Trajectory Prediction of Hypersonic Glide Vehicle Based on Deep Learning

Zhang, Junbiao; Xiong, Jiajun; Li, Lingzhi; Xi, Qiushi; Chen, Xin; Li, Fan；2022；IEEE Access。

**方法**：将运动状态识别与未来轨迹预测作为关联模块。

**输入**：历史飞行状态序列；具体雷达处理条件需要阅读全文确认。

**导数**：不应从网络名称推断其已经解决高阶导数观测问题。

**证据**：原文摘要/题录核对；出版社入口受限

**边界**：出版社入口受限；仅依据原文摘要和题录给出高层定位。

[在统一题录中阅读](../../../../index.html#file=assets%2Fpaper%2FREADING_LIST.html&anchor=Zhang2022HGV) · [原始来源](https://doi.org/10.1109/ACCESS.2022.3150830)

## Li2022Intent — Intelligent Trajectory Prediction Algorithm for Reentry Glide Target Based on Intention Inference

Li, Mingjie; Zhou, Chijun; Shao, Lei; Lei, Humin; Luo, Changxin；2022；Applied Sciences。

**方法**：结合参数预测与意图推断，利用额外场景先验描述未来运动。

**输入**：历史飞行数据及场景/候选意图信息。

**导数**：涉及参数估计与预测，不能简化成仅用位置的一次差分。

**证据**：出版社摘要与题录核对

**边界**：场景和意图先验比本文位姿输入更强；不直接作为同输入对照。

[在统一题录中阅读](../../../../index.html#file=assets%2Fpaper%2FREADING_LIST.html&anchor=Li2022Intent) · [原始来源](https://www.mdpi.com/2076-3417/12/21/10796)

## Lu2024PhysNODE — Enhanced Trajectory Forecasting for Hypersonic Glide Vehicle via Physics-Embedded Neural ODE

Lu, Shaoning; Qian, Yue；2024；Drones。

**方法**：由网络表示未知气动相关量，并与物理状态传播结合，区别于仅加物理损失。

**输入**：可观测飞行状态，包含速度等信息；不是纯位置观测设定。

**导数**：物理方程中的状态导数与从含噪位置估计导数是两个问题。

**证据**：出版社摘要及方法/数据可用性段落核对

**边界**：验证来自模拟HGV数据；数据需向作者申请，不能称公开可复现基准。

[在统一题录中阅读](../../../../index.html#file=assets%2Fpaper%2FREADING_LIST.html&anchor=Lu2024PhysNODE) · [原始来源](https://www.mdpi.com/2504-446x/8/8/377)

## Liang2025Maneuver — Trajectory Prediction Algorithm Based on Maneuver Analysis for Hypersonic Glide Vehicles in a Deep Neural Network

Liang, Xinru; Gao, Changsheng; Jing, Wuxing；2025；Astrodynamics。

**方法**：分析机动模式后使用不同序列预测思路，并引入学习模型处理复杂模式。

**输入**：历史飞行状态及机动相关特征。

**导数**：特征由何种测量/估计器获得，仍需阅读全文核对。

**证据**：出版社摘要及2025卷期元数据核对

**边界**：2025正式卷期；DOI中的2024不是卷期年份。无原文同协议数值复现。

[在统一题录中阅读](../../../../index.html#file=assets%2Fpaper%2FREADING_LIST.html&anchor=Liang2025Maneuver) · [原始来源](https://www.sciopen.com/article/10.1007/s42064-024-0257-x)

## Lian2025Partial — Hypersonic Trajectory Prediction Based on Partially Observable Information

Lian, Fangjia; Li, Bangjie; Yang, Qisong; Zhao, Jiufen；2025；Advances in Space Research。

**方法**：以DCAR框架研究稀疏遥测下的再入轨迹预测。

**输入**：部分可观测/稀疏遥测信息；具体状态通道未核实。

**导数**：不能将“部分可观测”自动解释为“仅含噪位置”。

**证据**：出版社索引摘要核对；本次全文访问失败

**边界**：论文摘要面向再入预测；非合作性需按输入条件判断，而非按目标类别判断。

[在统一题录中阅读](../../../../index.html#file=assets%2Fpaper%2FREADING_LIST.html&anchor=Lian2025Partial) · [原始来源](https://www.sciencedirect.com/science/article/pii/S0273117725007744)

## Cai2026Missing — Convolutional Interactive Learning Network with Auxiliary Features for Hypersonic Glide Vehicle Trajectory Prediction under Data Missing Scenarios

Cai, Yuepeng; Zhuang, Xuebin; Zhong, Yuanfu; Xie, Heng；2026；Aerospace Science and Technology。

**方法**：研究辅助特征与卷积交互学习在缺测轨迹预测中的作用。

**输入**：含缺测的历史序列和辅助特征。

**导数**：辅助量是否由位置派生、是否用未来补值，需要阅读全文审计。

**证据**：出版社摘要、题名和2026卷期核对；全文未读取

**边界**：只作前沿补充，不据摘要编造架构、缺测填补流程或因果性结论。

[在统一题录中阅读](../../../../index.html#file=assets%2Fpaper%2FREADING_LIST.html&anchor=Cai2026Missing) · [原始来源](https://www.sciencedirect.com/science/article/pii/S1270963826006024)

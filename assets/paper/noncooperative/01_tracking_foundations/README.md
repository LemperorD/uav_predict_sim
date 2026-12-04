# 经典机动目标：随机运动模型与多模型估计

[返回门户题录](../../../../index.html#file=assets%2Fpaper%2FREADING_LIST.html)

## Singer1970 — Estimating Optimal Tracking Filter Performance for Manned Maneuvering Targets

Singer, Robert A.；1970；IEEE Transactions on Aerospace and Electronic Systems。

**方法**：将机动的不确定性纳入目标运动模型，并采用Kalman滤波评价状态估计精度。

**输入**：距离、方位、仰角等传感器观测组合。

**导数**：速度和加速度属于待估状态，而非必须直接提供的测量。

**证据**：出版社摘要与题录核对；本次未读取全文

**边界**：跟踪滤波基础文献；不能把稳态滤波精度当作任意长时域预测精度。

[在统一题录中阅读](../../../../index.html#file=assets%2Fpaper%2FREADING_LIST.html&anchor=Singer1970) · [原始来源](https://ieeexplore.ieee.org/abstract/document/4103555/authors)

## Blom1988 — The Interacting Multiple Model Algorithm for Systems with Markovian Switching Coefficients

Blom, Henk A. P.; Bar-Shalom, Yaakov；1988；IEEE Transactions on Automatic Control。

**方法**：以多模型和模式切换处理单一模型难以覆盖的动态行为，是IMM的基础来源。

**输入**：状态空间模型下的测量序列；不是特定飞行器传感器方案。

**导数**：状态在多个模型下递推估计；不是对位置直接作高阶差分。

**证据**：题录由作者原文及后续论文参考文献交叉核对；原文入口受限

**边界**：原文入口受限；只用于IMM出处和总体定位，不展开未核实实现细节。

[在统一题录中阅读](../../../../index.html#file=assets%2Fpaper%2FREADING_LIST.html&anchor=Blom1988) · [原始来源](https://doi.org/10.1109/9.1299)

## Li2003Models — Survey of Maneuvering Target Tracking. Part I: Dynamic Models

Li, X. Rong; Jilkov, Vesselin P.；2003；IEEE Transactions on Aerospace and Electronic Systems。

**方法**：梳理机动目标运动模型；用作比较不同运动假设的总入口。

**输入**：跨传感器的目标跟踪问题。

**导数**：重点阅读速度、加速度与转弯相关状态的建模假设。

**证据**：题录及原始研究参考文献核对；全文待阅读

**边界**：本次正文入口受限；不据题录宣称某个模型在本文数据上最优。

[在统一题录中阅读](../../../../index.html#file=assets%2Fpaper%2FREADING_LIST.html&anchor=Li2003Models) · [原始来源](https://doi.org/10.1109/TAES.2003.1261132)

## Li2005Multiple — Survey of Maneuvering Target Tracking. Part V: Multiple-Model Methods

Li, X. Rong; Jilkov, Vesselin P.；2005；IEEE Transactions on Aerospace and Electronic Systems。

**方法**：系统比较多个模型/滤波器同时工作的估计方法及其结构变化。

**输入**：通用机动目标的测量序列。

**导数**：把导数状态估计与运动模式不确定性一起处理。

**证据**：出版社摘要与题录核对；本次未读取全文

**边界**：综述中的模型协作不是目标主动共享信息的“合作”。

[在统一题录中阅读](../../../../index.html#file=assets%2Fpaper%2FREADING_LIST.html&anchor=Li2005Multiple) · [原始来源](https://ieeexplore.ieee.org/abstract/document/1561886)

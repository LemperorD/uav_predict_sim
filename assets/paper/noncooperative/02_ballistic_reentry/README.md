# 弹道与再入目标：状态、未知输入与物理参数

[返回门户题录](../../../../index.html#file=assets%2Fpaper%2FREADING_LIST.html)

## Li2010Ballistic — Survey of Maneuvering Target Tracking. Part II: Motion Models of Ballistic and Space Targets

Li, X. Rong; Jilkov, Vesselin P.；2010；IEEE Transactions on Aerospace and Electronic Systems。

**方法**：弹道和空间目标运动建模的综述入口，便于理解不同飞行阶段的先验差异。

**输入**：目标跟踪中的外部观测；具体测量依论文设置。

**导数**：阅读时核对运动状态与未知参数是否联合估计。

**证据**：期刊题录与原作者早期会议摘要交叉核对；2010全文未读取

**边界**：已核对2010期刊题录；2001同系列会议版本不等同于最终期刊全文。

[在统一题录中阅读](../../../../index.html#file=assets%2Fpaper%2FREADING_LIST.html&anchor=Li2010Ballistic) · [原始来源](https://doi.org/10.1109/TAES.2010.5417150)

## Huang2014Reentry — Estimator Design for Re-entry Targets

Huang, Chun-Wei; Lin, Chun-Liang; Lin, Yu-Ping；2014；ISA Transactions。

**方法**：结合输入估计与EKF，研究再入目标运动状态及未知物理量的估计。

**输入**：地基雷达观测。

**导数**：显式估计位置、速度、机动加速度与弹道系数。

**证据**：出版社原文摘要与题录核对；全文未读取

**边界**：主要是估计器研究；不直接证明未来整条轨迹的多步预测能力。

[在统一题录中阅读](../../../../index.html#file=assets%2Fpaper%2FREADING_LIST.html&anchor=Huang2014Reentry) · [原始来源](https://doi.org/10.1016/j.isatra.2013.11.010)

## Wang2017Boost — Trajectory Estimation for Ballistic Missile in Boost Stage Using Robust Filtering

Wang, Xiaogang; Qin, Wutao; Bai, Yuliang; Cui, Naigang；2017；IET Radar, Sonar & Navigation。

**方法**：研究非高斯观测噪声下的鲁棒非线性滤波。

**输入**：星载视线观测；与直接三维位置输入不同。

**导数**：用非线性状态模型从外部观测递推估计。

**证据**：出版社摘要与题录核对

**边界**：题名中的trajectory estimation主要是跟踪估计；不等于长时域轨迹forecasting。

[在统一题录中阅读](../../../../index.html#file=assets%2Fpaper%2FREADING_LIST.html&anchor=Wang2017Boost) · [原始来源](https://ietresearch.onlinelibrary.wiley.com/doi/10.1049/iet-rsn.2016.0335)

## Zang2025DKTP — Trajectory Prediction Algorithm of Ballistic Missile Driven by Data and Knowledge

Zang, Hongyan; Gao, Changsheng; Hu, Yudong; Jing, Wuxing；2025；Defence Technology。

**方法**：结合知识驱动运动模型与神经网络参数映射，用于未来轨迹预测。

**输入**：跟踪阶段获得的目标运动状态；不能视为原始含噪位置直接输入。

**导数**：前端状态获取与后端模型预测分开，需要分别审视。

**证据**：出版社摘要核对；公开原文方法框架可查；未复现实验

**边界**：已存在“学习运动参数+物理模型预测”先例；未比较作者数字与本项目结果。

[在统一题录中阅读](../../../../index.html#file=assets%2Fpaper%2FREADING_LIST.html&anchor=Zang2025DKTP) · [原始来源](https://www.sciencedirect.com/science/article/pii/S2214914725000406)

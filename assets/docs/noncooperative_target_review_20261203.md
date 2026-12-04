# 非合作机动目标轨迹预测：跨对象文献调研

核对日期：2026-12-03。检索从一般机动目标建模与跟踪，扩展至弹道/再入目标、拦截相关预测、高超声速目标、固定翼和混合空中目标。此处整理公开研究的任务、输入和方法思想，不包含制导实现、拦截参数或武器系统优化。

[统一分类题录](../../index.html#file=assets%2Fpaper%2FREADING_LIST.html) · [分类目录](../paper/noncooperative/README.md) · [BibTeX](related_work.bib) · [中文正文](related_work.md) · [英文正文](related_work_en.md)

## 最重要的结论

1. 非合作是**信息条件**，不是机型名称：不能获得目标主动共享的计划、控制或真实状态。飞机、弹道目标或多旋翼都可能符合这一条件；但研究这些对象的论文，也可能假定已知状态、环境或参数，不能仅凭对象名称就认作纯外部观测预测。
2. 相关工作确实不止四旋翼。传统目标研究已长期处理未知机动和隐状态；新的序列模型与概率预测进一步考虑多种可能未来。
3. “速度、加速度不可直接测得”不是尚无人处理的空白。状态滤波、未知输入估计、学习式隐状态和实时数值微分均有先例。本文更适合研究**特定位姿观测约束下的估计误差及其对未来预测的影响**。
4. “物理+神经网络”也已有跨对象先例。需要具体说明本文解决了什么输入限制、估计误差或预测耦合问题，而不能只以这种组合方式作为创新。

## 他们怎样处理未来运动：六条研究路线

| 路线 | 当前状态怎样获得 | 未来运动怎样表示 | 代表文献 | 需要保留的边界 |
| --- | --- | --- | --- | --- |
| 随机运动模型与滤波 | 从外部测量估计隐状态 | 在运动假设下传播状态与不确定性 | Singer1970；Li2003Models | 好的当前滤波不自动保证未来机动预测 |
| 多模型与模式不确定性 | 并行估计不同运动假设 | 保留多个模型及其权重 | Blom1988；Li2005Multiple | 模型集合的覆盖范围与目标主动合作是两回事 |
| 物理状态/未知输入估计 | 联合估计运动状态及未知量 | 物理先验支持状态传播；是否验证多步未来需逐篇检查 | Huang2014Reentry；Wang2017Boost | 两篇主要评价估计；不能直接认作长时域forecasting |
| 序列预测或机动模式学习 | 接收历史观测或前端估计状态 | 学习历史与未来运动的关系 | Satir2021；Zhang2022HGV；Liang2025Maneuver | 需要核对输入是否含真实速度、模式标签或其他先验 |
| 物理与学习结合 | 前端状态与隐含参数分开处理 | 物理模型与学习模块共同描述运动 | Lu2024PhysNODE；Zang2025DKTP | “用方程计算导数”不等于“从含噪位置估计导数” |
| 概率/多种未来 | 观测航迹或带条件参数的状态 | 未来位置分布或代表性轨迹分支 | Schneider2024/2025；Lee2026PRISM | 概率预测不能只用单一平均轨迹误差评价全部能力 |

这些路线是文献层面的分类，不是本文已经实现或验证的额外baseline。

## 与导数估计最相关的阅读线索

**Singer → Huang → Verma。** 前者是机动目标隐状态估计的经典背景；Huang等明确研究未知机动加速度和物理参数的估计；Verma与Bernstein则直接从位置数据进行实时数值微分，并将导数估计用于几何目标跟踪。它们分别体现“在过程模型中估计隐状态”和“显式微分后进行状态估计”两种思路。[Singer原始摘要](https://ieeexplore.ieee.org/abstract/document/4103555/authors)、[Huang原文入口](https://doi.org/10.1016/j.isatra.2013.11.010)、[Verma作者摘要](https://arxiv.org/abs/2501.04262)。

Verma工作中的Frenet–Serret标架描述运动轨迹的几何结构，不能直接当作视觉观测获得的目标机体姿态。它主要是目标跟踪研究，是否改善统一时域下的未来轨迹预测仍需另证。由此，本文不宜声称首次把数值微分用于目标运动估计。

**Lu → Zang。** 两项研究展示物理结构与学习结合的不同对象。应重点比较可获取状态、未知量的语义，以及观测前端和预测后端是否分开；不应把它们的飞行状态条件删掉后，直接称为本文纯位姿设定的同输入基线。[PhysNODE](https://www.mdpi.com/2504-446x/8/8/377)、[DKTP](https://www.sciencedirect.com/science/article/pii/S2214914725000406)。

**Schneider → PRISM。** 它们说明当前状态相近也可能对应不同未来。后者明确研究不同空中目标类别，而且仅用观测输入；不过其验证是二维模拟，不能迁移成三维实机结论。[会议官方摘要](https://eurognc.ceas.org/archive/EuroGNC2024/html/CEAS-GNC-2024-103.html)、[作者期刊版本](https://arxiv.org/abs/2504.01851)、[PRISM正文](https://www.mdpi.com/2226-4310/13/10/931)。

## 按对象与任务分类的新增文献卡片

证据说明：“方法段核对”表示看到了相关正文部分，不表示逐页精读；“摘要核对”只支持高层方法归纳；“题录核对”不用于推断实现细节。所有新增文章均保留在线入口；本轮没有新增本地PDF，避免把链接误标成离线全文。

### 经典机动目标：随机运动模型与多模型估计

#### Singer1970 — Estimating Optimal Tracking Filter Performance for Manned Maneuvering Targets

- **作者/年份/出处**：Singer, Robert A.；1970；IEEE Transactions on Aerospace and Electronic Systems。
- **任务与方法**：将机动的不确定性纳入目标运动模型，并采用Kalman滤波评价状态估计精度。
- **观测与状态条件**：距离、方位、仰角等传感器观测组合。
- **导数状态处理**：速度和加速度属于待估状态，而非必须直接提供的测量。
- **证据范围**：出版社摘要与题录核对；本次未读取全文。
- **阅读边界**：跟踪滤波基础文献；不能把稳态滤波精度当作任意长时域预测精度。
- **入口**：[原始来源 / DOI](https://ieeexplore.ieee.org/abstract/document/4103555/authors)。

#### Blom1988 — The Interacting Multiple Model Algorithm for Systems with Markovian Switching Coefficients

- **作者/年份/出处**：Blom, Henk A. P.; Bar-Shalom, Yaakov；1988；IEEE Transactions on Automatic Control。
- **任务与方法**：以多模型和模式切换处理单一模型难以覆盖的动态行为，是IMM的基础来源。
- **观测与状态条件**：状态空间模型下的测量序列；不是特定飞行器传感器方案。
- **导数状态处理**：状态在多个模型下递推估计；不是对位置直接作高阶差分。
- **证据范围**：题录由作者原文及后续论文参考文献交叉核对；原文入口受限。
- **阅读边界**：原文入口受限；只用于IMM出处和总体定位，不展开未核实实现细节。
- **入口**：[原始来源 / DOI](https://doi.org/10.1109/9.1299)。

#### Li2003Models — Survey of Maneuvering Target Tracking. Part I: Dynamic Models

- **作者/年份/出处**：Li, X. Rong; Jilkov, Vesselin P.；2003；IEEE Transactions on Aerospace and Electronic Systems。
- **任务与方法**：梳理机动目标运动模型；用作比较不同运动假设的总入口。
- **观测与状态条件**：跨传感器的目标跟踪问题。
- **导数状态处理**：重点阅读速度、加速度与转弯相关状态的建模假设。
- **证据范围**：题录及原始研究参考文献核对；全文待阅读。
- **阅读边界**：本次正文入口受限；不据题录宣称某个模型在本文数据上最优。
- **入口**：[原始来源 / DOI](https://doi.org/10.1109/TAES.2003.1261132)。

#### Li2005Multiple — Survey of Maneuvering Target Tracking. Part V: Multiple-Model Methods

- **作者/年份/出处**：Li, X. Rong; Jilkov, Vesselin P.；2005；IEEE Transactions on Aerospace and Electronic Systems。
- **任务与方法**：系统比较多个模型/滤波器同时工作的估计方法及其结构变化。
- **观测与状态条件**：通用机动目标的测量序列。
- **导数状态处理**：把导数状态估计与运动模式不确定性一起处理。
- **证据范围**：出版社摘要与题录核对；本次未读取全文。
- **阅读边界**：综述中的模型协作不是目标主动共享信息的“合作”。
- **入口**：[原始来源 / DOI](https://ieeexplore.ieee.org/abstract/document/1561886)。

### 弹道与再入目标：状态、未知输入与物理参数

#### Li2010Ballistic — Survey of Maneuvering Target Tracking. Part II: Motion Models of Ballistic and Space Targets

- **作者/年份/出处**：Li, X. Rong; Jilkov, Vesselin P.；2010；IEEE Transactions on Aerospace and Electronic Systems。
- **任务与方法**：弹道和空间目标运动建模的综述入口，便于理解不同飞行阶段的先验差异。
- **观测与状态条件**：目标跟踪中的外部观测；具体测量依论文设置。
- **导数状态处理**：阅读时核对运动状态与未知参数是否联合估计。
- **证据范围**：期刊题录与原作者早期会议摘要交叉核对；2010全文未读取。
- **阅读边界**：已核对2010期刊题录；2001同系列会议版本不等同于最终期刊全文。
- **入口**：[原始来源 / DOI](https://doi.org/10.1109/TAES.2010.5417150)；[原作者早期会议稿（2001，非2010最终版）](https://citeseerx.ist.psu.edu/document?doi=0bba28b3f0c6bf64714e2d4943b8cf5b71e3dce7&repid=rep1&type=pdf)。

#### Huang2014Reentry — Estimator Design for Re-entry Targets

- **作者/年份/出处**：Huang, Chun-Wei; Lin, Chun-Liang; Lin, Yu-Ping；2014；ISA Transactions。
- **任务与方法**：结合输入估计与EKF，研究再入目标运动状态及未知物理量的估计。
- **观测与状态条件**：地基雷达观测。
- **导数状态处理**：显式估计位置、速度、机动加速度与弹道系数。
- **证据范围**：出版社原文摘要与题录核对；全文未读取。
- **阅读边界**：主要是估计器研究；不直接证明未来整条轨迹的多步预测能力。
- **入口**：[原始来源 / DOI](https://doi.org/10.1016/j.isatra.2013.11.010)。

#### Wang2017Boost — Trajectory Estimation for Ballistic Missile in Boost Stage Using Robust Filtering

- **作者/年份/出处**：Wang, Xiaogang; Qin, Wutao; Bai, Yuliang; Cui, Naigang；2017；IET Radar, Sonar & Navigation。
- **任务与方法**：研究非高斯观测噪声下的鲁棒非线性滤波。
- **观测与状态条件**：星载视线观测；与直接三维位置输入不同。
- **导数状态处理**：用非线性状态模型从外部观测递推估计。
- **证据范围**：出版社摘要与题录核对。
- **阅读边界**：题名中的trajectory estimation主要是跟踪估计；不等于长时域轨迹forecasting。
- **入口**：[原始来源 / DOI](https://ietresearch.onlinelibrary.wiley.com/doi/10.1049/iet-rsn.2016.0335)。

#### Zang2025DKTP — Trajectory Prediction Algorithm of Ballistic Missile Driven by Data and Knowledge

- **作者/年份/出处**：Zang, Hongyan; Gao, Changsheng; Hu, Yudong; Jing, Wuxing；2025；Defence Technology。
- **任务与方法**：结合知识驱动运动模型与神经网络参数映射，用于未来轨迹预测。
- **观测与状态条件**：跟踪阶段获得的目标运动状态；不能视为原始含噪位置直接输入。
- **导数状态处理**：前端状态获取与后端模型预测分开，需要分别审视。
- **证据范围**：出版社摘要核对；公开原文方法框架可查；未复现实验。
- **阅读边界**：已存在“学习运动参数+物理模型预测”先例；未比较作者数字与本项目结果。
- **入口**：[原始来源 / DOI](https://www.sciencedirect.com/science/article/pii/S2214914725000406)。

### 拦截相关文献：目标未来轨迹与概率预测

#### Satir2021 — Nonlinear Model Based Guidance with Deep Learning Based Target Trajectory Prediction Against Aerial Agile Attack Patterns

- **作者/年份/出处**：Satir, A. Sadik; Demir, Umut; Sever, Gulay Goktas; Ure, N. Kemal；2021；American Control Conference / author arXiv version。
- **任务与方法**：利用LSTM学习模拟机动模式，作为下游预测控制的信息来源。
- **观测与状态条件**：模拟机动序列；观测噪声及可用状态需阅读全文核对。
- **导数状态处理**：研究包含目标加速度预测，但不能默认等于从含噪位置恢复当前加速度。
- **证据范围**：作者预印本摘要与ACC接收说明核对。
- **阅读边界**：主要下游指标包含脱靶量；不与本文ADE/FDE直接混合。
- **入口**：[原始来源 / DOI](https://arxiv.org/abs/2104.02491)。

#### Schneider2024 — Trajectory Prediction for Missile Targets: A Probabilistic Approach Using Machine Learning

- **作者/年份/出处**：Schneider, Marc; Loureiro, Renato; Cunis, Torbjørn; Fichter, Walter；2024；Proceedings of the CEAS EuroGNC Conference。
- **任务与方法**：用条件归一化流学习目标未来位置的概率分布，显式保留随机机动的不确定性。
- **观测与状态条件**：预测时间与描述目标动态的条件参数。
- **导数状态处理**：重点不是数值微分；需要核对条件状态和参数的获取方式。
- **证据范围**：会议官方摘要、作者信息与BibTeX核对。
- **阅读边界**：包含随机、确定性和弹道目标的模拟概念验证；不是只给位置即可适用的保证。
- **入口**：[原始来源 / DOI](https://eurognc.ceas.org/archive/EuroGNC2024/html/CEAS-GNC-2024-103.html)。

#### Schneider2025 — Virtual Target Trajectory Prediction for Stochastic Targets

- **作者/年份/出处**：Schneider, Marc; Loureiro, Renato; Cunis, Torbjørn; Fichter, Walter；2025；Journal of Guidance, Control, and Dynamics / author arXiv version。
- **任务与方法**：预测未来位置分布，并用代表性轨迹表达多种可能未来。
- **观测与状态条件**：初始状态和动态参数等条件；来自轨迹数据训练。
- **导数状态处理**：不直接解决含噪位姿到高阶导数的统一恢复问题。
- **证据范围**：作者摘要与方法引言核对；arXiv注明2025-11-24期刊在线发表。
- **阅读边界**：与2024会议工作是相关研究线，不能当作两个完全独立的技术家族。
- **入口**：[原始来源 / DOI](https://arxiv.org/html/2504.01851v2)；[作者版本与出版状态](https://arxiv.org/abs/2504.01851)。

### 高超声速目标：机动模式、物理融合与稀疏观测

#### Zhang2022HGV — Motion State Recognition and Trajectory Prediction of Hypersonic Glide Vehicle Based on Deep Learning

- **作者/年份/出处**：Zhang, Junbiao; Xiong, Jiajun; Li, Lingzhi; Xi, Qiushi; Chen, Xin; Li, Fan；2022；IEEE Access。
- **任务与方法**：将运动状态识别与未来轨迹预测作为关联模块。
- **观测与状态条件**：历史飞行状态序列；具体雷达处理条件需要阅读全文确认。
- **导数状态处理**：不应从网络名称推断其已经解决高阶导数观测问题。
- **证据范围**：原文摘要/题录核对；出版社入口受限。
- **阅读边界**：出版社入口受限；仅依据原文摘要和题录给出高层定位。
- **入口**：[原始来源 / DOI](https://doi.org/10.1109/ACCESS.2022.3150830)。

#### Li2022Intent — Intelligent Trajectory Prediction Algorithm for Reentry Glide Target Based on Intention Inference

- **作者/年份/出处**：Li, Mingjie; Zhou, Chijun; Shao, Lei; Lei, Humin; Luo, Changxin；2022；Applied Sciences。
- **任务与方法**：结合参数预测与意图推断，利用额外场景先验描述未来运动。
- **观测与状态条件**：历史飞行数据及场景/候选意图信息。
- **导数状态处理**：涉及参数估计与预测，不能简化成仅用位置的一次差分。
- **证据范围**：出版社摘要与题录核对。
- **阅读边界**：场景和意图先验比本文位姿输入更强；不直接作为同输入对照。
- **入口**：[原始来源 / DOI](https://www.mdpi.com/2076-3417/12/21/10796)。

#### Lu2024PhysNODE — Enhanced Trajectory Forecasting for Hypersonic Glide Vehicle via Physics-Embedded Neural ODE

- **作者/年份/出处**：Lu, Shaoning; Qian, Yue；2024；Drones。
- **任务与方法**：由网络表示未知气动相关量，并与物理状态传播结合，区别于仅加物理损失。
- **观测与状态条件**：可观测飞行状态，包含速度等信息；不是纯位置观测设定。
- **导数状态处理**：物理方程中的状态导数与从含噪位置估计导数是两个问题。
- **证据范围**：出版社摘要及方法/数据可用性段落核对。
- **阅读边界**：验证来自模拟HGV数据；数据需向作者申请，不能称公开可复现基准。
- **入口**：[原始来源 / DOI](https://www.mdpi.com/2504-446x/8/8/377)。

#### Liang2025Maneuver — Trajectory Prediction Algorithm Based on Maneuver Analysis for Hypersonic Glide Vehicles in a Deep Neural Network

- **作者/年份/出处**：Liang, Xinru; Gao, Changsheng; Jing, Wuxing；2025；Astrodynamics。
- **任务与方法**：分析机动模式后使用不同序列预测思路，并引入学习模型处理复杂模式。
- **观测与状态条件**：历史飞行状态及机动相关特征。
- **导数状态处理**：特征由何种测量/估计器获得，仍需阅读全文核对。
- **证据范围**：出版社摘要及2025卷期元数据核对。
- **阅读边界**：2025正式卷期；DOI中的2024不是卷期年份。无原文同协议数值复现。
- **入口**：[原始来源 / DOI](https://www.sciopen.com/article/10.1007/s42064-024-0257-x)。

#### Lian2025Partial — Hypersonic Trajectory Prediction Based on Partially Observable Information

- **作者/年份/出处**：Lian, Fangjia; Li, Bangjie; Yang, Qisong; Zhao, Jiufen；2025；Advances in Space Research。
- **任务与方法**：以DCAR框架研究稀疏遥测下的再入轨迹预测。
- **观测与状态条件**：部分可观测/稀疏遥测信息；具体状态通道未核实。
- **导数状态处理**：不能将“部分可观测”自动解释为“仅含噪位置”。
- **证据范围**：出版社索引摘要核对；本次全文访问失败。
- **阅读边界**：论文摘要面向再入预测；非合作性需按输入条件判断，而非按目标类别判断。
- **入口**：[原始来源 / DOI](https://www.sciencedirect.com/science/article/pii/S0273117725007744)。

#### Cai2026Missing — Convolutional Interactive Learning Network with Auxiliary Features for Hypersonic Glide Vehicle Trajectory Prediction under Data Missing Scenarios

- **作者/年份/出处**：Cai, Yuepeng; Zhuang, Xuebin; Zhong, Yuanfu; Xie, Heng；2026；Aerospace Science and Technology。
- **任务与方法**：研究辅助特征与卷积交互学习在缺测轨迹预测中的作用。
- **观测与状态条件**：含缺测的历史序列和辅助特征。
- **导数状态处理**：辅助量是否由位置派生、是否用未来补值，需要阅读全文审计。
- **证据范围**：出版社摘要、题名和2026卷期核对；全文未读取。
- **阅读边界**：只作前沿补充，不据摘要编造架构、缺测填补流程或因果性结论。
- **入口**：[原始来源 / DOI](https://www.sciencedirect.com/science/article/pii/S1270963826006024)。

### 通用目标：数值微分与几何状态估计

#### Verma2025 — Target Tracking Using the Invariant Extended Kalman Filter with Numerical Differentiation for Estimating Curvature and Torsion

- **作者/年份/出处**：Verma, Shashank; Bernstein, Dennis S.；2025；American Control Conference / author arXiv version。
- **任务与方法**：实时数值微分估计运动导数，并结合几何运动表示与IEKF进行目标跟踪。
- **观测与状态条件**：位置观测；导数并非假定可直接获得。
- **导数状态处理**：明确估计速度、加速度与jerk，再用于运动状态估计。
- **证据范围**：作者摘要和ACC原文首页核对。
- **阅读边界**：是“数值微分+状态估计”的直接先例，但主要评价跟踪，不能自动当作未来轨迹预测结论。
- **入口**：[原始来源 / DOI](https://arxiv.org/abs/2501.04262)；[作者公开ACC原文](https://dsbaero.engin.umich.edu/wp-content/uploads/sites/441/2025/08/ShashankACC2025_targettracking-1.pdf)。

### 固定翼及混合空中目标：非合作预测与不确定性

#### Kang2017 — Sense and Avoid Based on Visual Pose Estimation for Small UAS

- **作者/年份/出处**：Kang, Changkoo; Davis, Jason; Woolsey, Craig A.; Choi, Seongim；2017；IEEE/RSJ International Conference on Intelligent Robots and Systems。
- **任务与方法**：视觉目标位姿与运动预测相结合的固定翼案例。
- **观测与状态条件**：视觉位置与姿态估计；与多旋翼模型不同。
- **导数状态处理**：姿态可补充运动推断，但不代表导数或未来控制都已知。
- **证据范围**：沿用2026-12-02记录；本次未重新读到原文。
- **阅读边界**：从旧补充文献提升为分类阅读项；本次原文入口受限，沿用此前核对记录。
- **入口**：[原始来源 / DOI](https://par.nsf.gov/servlets/purl/10051493)。

#### Badve2021 — Robust Online Trajectory Prediction for Non-cooperative Small Unmanned Aerial Systems

- **作者/年份/出处**：Badve, Prathamesh M.；2021；Virginia Tech, Master of Science thesis。
- **任务与方法**：采用粒子滤波研究在线预测与不确定性区域表达，包含真实和模拟数据。
- **观测与状态条件**：非合作小型UAS轨迹数据；包括固定翼数据背景。
- **导数状态处理**：运动状态以概率推断处理，不要求将所有导数直接作为传感器测量。
- **证据范围**：学校公开原文封面和摘要核对。
- **阅读边界**：学位论文不是期刊；正文封面日期为2021-12-14，文件名2022不可当作论文年份。
- **入口**：[原始来源 / DOI](https://vtechworks.lib.vt.edu/bitstream/handle/10919/107851/Badve_P_T_2022.pdf?sequence=1)。

#### Lee2026PRISM — PRISM: Probabilistic Trajectory Prediction of Non-Cooperative Aerial Objects for Risk-Aware Path Planning in Urban Air Mobility Operations

- **作者/年份/出处**：Lee, Hyeon Jun; Shin, Jun Yong; Gwak, In Yong; Lee, Youngjae; Lee, Jae-Woo；2026；Aerospace。
- **任务与方法**：从传感器航迹预测多种未来分支及其概率，覆盖不同空中目标类别。
- **观测与状态条件**：模拟雷达观测及其不确定性；不提供真实速度、真实航向或目标类别作为预测输入。
- **导数状态处理**：历史速度特征由有效观测构建，并显式处理缺测。
- **证据范围**：出版社正文观测模型、输入定义和摘要核对。
- **阅读边界**：仅二维水平面仿真；类别含飞机、鸟和漂移物，不能称已经验证完整三维实机预测。
- **入口**：[原始来源 / DOI](https://www.mdpi.com/2226-4310/13/10/931)。

## Related Work怎样扩充

建议逻辑改为：一般轨迹预测应用与方法 → 跨对象非合作机动目标研究 → 自身/受控四旋翼 → 非合作无人机 → 含噪位姿下的导数估计 → 本文定位。

跨对象部分正文控制在3–4段，详细文献留在题录：先说明随机运动/多模型估计，再说明物理与学习预测，最后说明概率未来与输入差异。不要按导弹、飞机、无人机分别堆出几页网络名称。

可以突出的问题是：在目标控制不可得、仅有含噪历史位姿的限制下，怎样评价前端导数误差与后端预测结构的共同影响。不能声称首次估计未知加速度、首次融合物理与学习，或导数更准确就必然消除未来机动的不确定性。

## 下一轮阅读顺序

1. 第一组：Singer1970、Huang2014Reentry、Verma2025。整理“滤波估计导数”和“显式微分”的区别。
2. 第二组：Lu2024PhysNODE、Zang2025DKTP。明确物理结构的作用位置与状态输入边界。
3. 第三组：Schneider2024/2025、Lee2026PRISM。理解多种未来及概率输出。
4. 第四组：Li2003Models、Li2005Multiple及其他对象专用文献。补齐分类，逐篇核对全文。

本轮没有新增武器场景baseline或改变已有仿真成绩。Cai2026Missing等摘要级条目作为阅读补充；Li2010Ballistic的早期会议版本与最终期刊版本、Badve论文封面年份与文件名年份、Schneider会议版与期刊版，均已分别标明。

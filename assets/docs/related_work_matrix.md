# 相关文献与实验实现映射

核对日期为2026年12月2日。正文引用键见 [BibTeX](related_work.bib)。本表用于解释文献与baseline选择，不将作者性能数值迁移到本项目。正文、摘要、元数据分别列出证据范围；公开入口不等同于已完成独立复现。

## 核心预测与动力学文献

| 引用键 | 文献及可核对入口 | 可支持的结论与输入边界 | 本项目安排 |
| --- | --- | --- | --- |
| Tang2025 | Tang, Ng, Li, Yang. A learning-based interacting multiple model filter for trajectory prediction of small multirotor drones considering differential sequences. TRC 174, 105115. [机构摘要与元数据](https://scholars.cityu.edu.hk/en/publications/a-learning-based-interacting-multiple-model-filter-for-trajectory/)，本地原文 `assets/paper/1-s2.0-S0968090X25001196-main.pdf` | 并行预测P/V/A后学习式IMM融合，17种无人机数据；本地实现选择另见 `assets/plan/20261111-limm.md`，不是作者代码或表格复现 | B09 LIMM-Adapted；必须新协议重训 |
| Nacar2025 | Nacar et al. VECTOR: Velocity-Enhanced GRU Neural Network for Real-Time 3D UAV Trajectory Prediction. Drones 9(1), 8. [全文](https://www.mdpi.com/2504-446X/9/1/8)，[作者ROS代码](https://github.com/mzahana/drone_path_predictor_ros) | 历史速度表示及未来速度/位置预测；输入速度来源、归一化及窗口划分需要在复现中逐项核对。Mid-Air属于合成数据，UZH-FPV属于真实数据 | B08；方法适配前不冒称官方实现 |
| Xie2022 | Xie, Chen. Efficient and Robust Online Trajectory Prediction for Non-Cooperative Unmanned Aerial Vehicles. JAIS 19(2), 143–153. [DOI](https://doi.org/10.2514/1.I010997)，[作者学位论文第6章](https://vtechworks.lib.vt.edu/bitstream/handle/10919/98806/Xie_G_D_2020.pdf)，[作者MATLAB代码](https://github.com/GuangruiXieVT/Robust-GPR-based-online-trajectory-prediction-for-UAVs) | 期刊元数据与作者同题章节支持在线GPR、统一置信界、变化点检测及数据裁剪；学位论文版本与最终期刊正文不视为完全相同 | 外部扩展首选；本轮主表不新增完整GPR |
| Kang2017 | Kang, Davis, Woolsey, Choi. Sense and Avoid Based on Visual Pose Estimation for Small UAS. IROS 2017. [公开原文](https://par.nsf.gov/servlets/purl/10051493) | 利用目标位姿预测固定翼未来运动；机型与多旋翼不同 | 论证姿态辅助预测已有先例；不能认作本项目Pose-KF的来源 |
| Pliska2024 | Pliska, Vrba, Báča, Saska. Towards Safe Mid-Air Drone Interception: Strategies for Tracking & Capture. RA-L 9(10), 8810–8817. [论文与期刊元数据](https://arxiv.org/abs/2405.13542) | 非合作目标状态估计含IMM及新测量模型；完整系统任务效果不能替代轨迹ADE/FDE | 支持选择经典多模型估计；B03是标准位置IMM，非该完整系统复现 |
| Perrusquia2024RC | Perrusquía, Guo. Reservoir Computing for Drone Trajectory Intent Prediction: A Physics Informed Approach. TCYB 54(9), 4939–4948. [作者原文](https://dspace.lib.cranfield.ac.uk/bitstream/1826/21253/1/Reservoir_computing_for_drone_trajectory-2024.pdf) | 物理反馈主要涉及预测误差动力学/反馈线性化；不能直接解释为完整刚体推力与力矩积分 | 物理融合分类与稳定性参考 |
| Perrusquia2024Intent | Perrusquía, Guo, Fraser, Wei. Uncovering drone intentions using control physics informed machine learning. Communications Engineering 3, 36. [全文](https://www.nature.com/articles/s44172-024-00179-3)，[代码](https://github.com/CKPerrusquia/CPhy-ML) | 多个任务涉及观测、控制信息及物理稳定化；不能将所有结果归入纯位姿未知输入预测 | 动捕实验和物理反馈参考；输入不等价时不进主表 |
| Islam2026 | Islam, Förster, Zhang, Fricke. Physics-guided residual learning for phase-aware UAV trajectory prediction in urban environments. Scientific Reports 16, 27073. [全文](https://www.nature.com/articles/s41598-026-67222-5) | 物理预测、序列模型、残差和阶段相关约束；阶段及历史特征条件需与本任务区分；正文中的时域/单步多步描述仍需在复现前详细核对 | 与动力学融合最接近的文献之一；后续如实现需单列适配说明 |
| Bauersfeld2021 | Bauersfeld, Kaufmann, Foehn, Sun, Scaramuzza. NeuroBEM: Hybrid Aerodynamic Quadrotor Model. RSS XVII. [会议原文入口](https://www.roboticsproceedings.org/rss17/p042.html)，[数据](https://rpg.ifi.uzh.ch/neuro_bem/Readme.html) | 气动模型与学习结合，涉及电机等额外变量；数据含动捕，部分导数来自机载与动捕融合 | 动力学建模/数据来源；不是仅位姿直接baseline |
| Serrano2024 | Serrano et al. Physics-Informed Neural Network for Multirotor Slung Load Systems Modeling. [作者预印本](https://arxiv.org/abs/2405.09428)，[公开正文](https://web.tecnico.ulisboa.pt/ist147939/publications/2024_ICRA_PINNsSlungLoad_postprint.pdf)，[代码数据](https://github.com/GilSerrano/pinn-air) | 离散动力学损失与松弛变量；未来控制被用于多步预测。BibTeX记录已核对的arXiv版本，不猜测会议页码 | 约束设计参考；不能把给定控制预测成绩与本任务直接比较 |

## 差分与前沿补充

| 引用键 | 文献与入口 | 证据及安排 |
| --- | --- | --- |
| vanBreugel2020 | Numerical Differentiation of Noisy Data: A Unifying Multi-Objective Optimization Framework. [作者论文](https://arxiv.org/abs/2009.01911)，[PyNumDiff](https://github.com/florisvb/PyNumDiff) | 含噪微分的保真与平滑权衡；使用库方法前检查因果性，不能将居中平滑带入实时前端 |
| Levant1998 | Robust Exact Differentiation via Sliding Mode Technique. Automatica 34(3), 379–384. [出版社](https://www.sciencedirect.com/science/article/pii/S0005109897002094) | 鲁棒实时微分理论；作为基础与可选对照，离散噪声性能需另行验证 |
| Yu2026 | Hybrid Trajectory Prediction for Non-Cooperative UAS Using Probabilistic LSTM-IMM Fusion. [ICUAS官方摘要](https://controls.papercept.net/conferences/conferences/ICUAS26/program/ICUAS26_ContentListWeb_4.html) | 本次仅核对官方摘要：LSTM-Gaussian与CV/CA/CT-IMM融合。未核对正文、数据与代码；不据摘要编造基线参数 |
| Ullah2026 | AeroCast: Probabilistic 3D Trajectory Prediction for Non-Cooperative Aerial Obstacles via Transformer-MDN Architecture. [作者预印本](https://arxiv.org/abs/2606.25122) | 预印本；概率位移预测、混合密度输出。概率任务扩展，不把摘要性能直接填主表 |

## 现有代码的名称与身份

现有 C++ Pose-KF 的工程解释依据本地 `Keypoint-Guided_Efficient_Pose_Estimation_and_Domain_Adaptation_for_Micro_Aerial_Vehicles.pdf`，公式解释与限制记录在 `src/predictor/README.md`。它与 Kang2017 的固定翼模型及 `uav_hybrid` 的 PoseGravity 均不是同一算法。

现有 C++ IMM 从 `Observation.velocity` 消费额外速度观测，主节点构造该速度时使用仿真速度加噪声。它不满足 B03 的纯位置输入条件；不能仅改显示名为 IMM-P。由同一位置派生速度后再作为独立观测更新，也需要处理相关性，不能直接复用原协方差设置。

现有 `uav_hybrid` 的 GRU-P/GRU-Pose 直接输出位置修正，不是 VECTOR。现有 Hybrid、Dynamics-RLS、神经差分是本项目的原型/候选，不因为出现在比较中就成为外部论文baseline。核心创新应由新方法定义及消融建立。

## 旧结果的使用边界

- `20261119-hybrid-pose-experiment.md` 的正式权重目录为 `outputs/hybrid_pose_final_run_20261119`；默认演示YAML仍可能指向早期run，不能作为新正式实验来源。
- 差分报告的共同平滑p/R实验隔离了导数贡献，但不同前端的历史预算并非全部一致，不直接支持同历史比较。
- 动力学报告的多个噪声种子复用场景真值，不是多个独立飞行实例。
- `limm_smoke_20261111` 是接口/小规模验证权重；其20 s预测成绩不与1 s或2 s方法比较。
- 新协议要求独立运行、保存配置/代码/数据/权重哈希；所有未运行的新表留空，不将历史结果重标为统一评测。


## 本次写作重排与新增来源（2026-12-02）

正文已按用户要求改为“领域概述→自身/受控系统→非合作预测→导数估计→本文定位”，原稿保存在related_work_previous_20261202.md。英文见related_work_en.md；LaTeX片段为related_work_zh.tex/related_work_en.tex。完整阅读安排及逐篇输入条件见reading_plan_20261202.md。

| 新引用键 | 已核对原始来源 | 用途 |
| --- | --- | --- |
| Rudenko2020 | [作者论文与出版DOI](https://arxiv.org/abs/1905.06113) | 一般分类背景；研究对象为人类，不当作无人机综述 |
| Torrente2021 | [作者论文](https://arxiv.org/abs/2102.05773)、[原文PDF](https://rpg.ifi.uzh.ch/docs/RAL21_Torrente.pdf) | 自身/受控四旋翼的GP残差与MPC；不是非合作目标baseline |
| Savitzky1964 | [出版社元数据](https://pubs.acs.org/doi/full/10.1021/ac60214a047) | 局部最小二乘微分基础；实时版本需说明末端因果拟合 |

本次进一步核对：VECTOR正文§1将位置/速度与传感器融合联系；不能写成作者在仅位姿输入下已解决同样的导数估计任务。PINN吊载§III-B明确给定未来控制。PGRL本地正文Eq.(25–31)含14维物理/运行特征加3维阶段编码，不能省略输入差异。Xie作者仓库确实提供依赖GPML的MATLAB入口Trajectory_GUCT.m；此前“没有代码”的笼统推断不适用。

本轮新增uav_benchmark中的IMM-P与Velocity-GRU；原表“待实现”状态是写作前的历史状态，最新实施/训练状态以baseline_formal_20261202/protocol.json及正式报告为准。旧C++ IMM仍保留其原始输入条件。

本次补充全文核对：[Pliska2024 §II-A](https://arxiv.org/html/2405.13542v2#S2.SS1)明确采用目标位置测量的CV/CA双模型IMM，递推恢复目标运动状态。其完整系统包括LiDAR检测及自身定位；本项目三模式IMM-P是标准方法适配，不是该系统逐项复现。


## 2026-12-03 跨对象扩展

统一题录已增加经典机动目标、弹道/再入、拦截相关概率预测、高超声速、通用数值微分、固定翼与混合空中目标分类。逐篇输入与证据范围见[跨对象调研](noncooperative_target_review_20261203.md)，结构化数据见`assets/paper/paper_catalog.json`。

本次仅扩展文献和正文，不改变既有baseline身份或成绩。Huang/Wang等估计器工作与未来轨迹预测分列；Schneider2024/2025作为相关会议/期刊研究线；Verma2025是“数值微分+几何滤波”先例；Lu2024PhysNODE与Zang2025DKTP是跨对象物理学习融合参考，其输入条件不自动等同于纯位姿预测。

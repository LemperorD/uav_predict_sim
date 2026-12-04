# 原13篇核心文献与本周阅读计划

2026-12-03新增跨对象文献见[完整分类题录](../../index.html#file=assets%2Fpaper%2FREADING_LIST.html)和[详细调研](noncooperative_target_review_20261203.md)。本文件保留原13篇入门安排，不代表当前题录总量。

时间：2026年12月2日（周三）至12月6日（周日）。目标是读完核心文献，能回答“已有方法使用了什么信息、怎样获得导数状态、物理模型作用在哪里、与本文差别是什么”。不是要求读完每篇的所有推导。配套：[中文正文](related_work.md)、[英文正文](related_work_en.md)、[引用库](related_work.bib)、[现有工作梳理](research_inventory_20261202.md)、[baseline协议](baseline_protocol.md)。

## 先读顺序与日程

| 日期 | 核心任务 | 文章 | 建议时间 | 当天产出 |
| --- | --- | --- | --- | --- |
| 12月2日 周三 | 建立大分类；理解自身/受控系统预测 | Rudenko2020（略读）；Torrente2021；Bauersfeld2021 | 2–3 h | 一张模型驱动/学习/融合分类图；列出自身预测可用的额外输入 |
| 12月3日 周四 | 从给定控制过渡到非合作预测 | Serrano2024；Pliska2024；Xie2022 | 3 h | 对照“给定未来控制”和“未知未来控制”；整理滤波与在线GPR各自作用 |
| 12月4日 周五 | 精读直接竞争文献 | Tang2025；Nacar2025 | 3–4 h | 画出P/V/A分支与融合流程；核对速度来源、窗口、归一化和积分 |
| 12月5日 周六 | 建立微分误差的论证 | vanBreugel2020；Savitzky1964（方法略读）；Levant1998 | 3 h | 一页噪声—平滑—延迟—幅值权衡；明确可部署因果版本 |
| 12月6日 周日 | 形成融合方法定位并修改正文 | Islam2026；Perrusquia2024RC；回看双语正文与baseline表 | 3 h | 一张物理融合位置图；写出2条可验证贡献和对应消融 |

最优先精读5篇：Tang2025、Nacar2025、vanBreugel2020、Islam2026、Pliska2024。时间不足时，先读这5篇以及NeuroBEM/PINN的输入条件；其余读摘要、方法图和结论即可。Rudenko是人类运动综述，只用于一般框架。

## 核心文献卡片

| 文献 | 阅读入口 | 重点定位 | 要回答的问题 | 放在正文哪里 |
| --- | --- | --- | --- | --- |
| **Tang2025** — A learning-based interacting multiple model filter for trajectory prediction of small multirotor drones considering differential sequences | [机构摘要/DOI](https://scholars.cityu.edu.hk/en/publications/a-learning-based-interacting-multiple-model-filter-for-trajectory/)；[已提交全文](../paper/1-s2.0-S0968090X25001196-main.pdf) | §3.2差分/模型结构，Fig.3/4、IMM公式、归一化与实验协议；本地公式映射见`assets/plan/20261111-limm.md` | 历史P/V/A怎样生成？各分支积分后融合什么量？哪些Q/R/转移参数可学习？ | 非合作目标、差分序列融合；最直接竞争者 |
| **Nacar2025 / VECTOR** — Velocity-Enhanced GRU Neural Network for Real-Time 3D UAV Trajectory Prediction | [公开全文](https://www.mdpi.com/2504-446X/9/1/8)；[作者代码](https://github.com/mzahana/drone_path_predictor_ros) | §1.1输入假设、§3架构、§4预处理、附录真实实验 | 历史速度已经由传感器融合提供，还是只由含噪位置重建？速度预测如何积分？归一化如何影响量纲？ | 非合作目标、速度表示；本项目仅作Velocity-GRU适配 |
| **vanBreugel2020** — Numerical Differentiation of Noisy Data: A Unifying Multi-Objective Optimization Framework | [作者论文](https://arxiv.org/abs/2009.01911)；[PyNumDiff](https://github.com/florisvb/PyNumDiff) | 方法比较、多目标优化、参数选择与频率/噪声关系 | 精度、平滑和数据保真如何权衡？哪些实现使用未来样本？ | 微分问题主引文 |
| **Islam2026 / PGRL** — Physics-guided residual learning for phase-aware UAV trajectory prediction in urban environments | [出版社全文](https://www.nature.com/articles/s41598-026-67222-5)；[公开全文备选](https://pmc.ncbi.nlm.nih.gov/articles/PMC13524917/)；[已提交PDF](../paper/2026_Physics_Guided_Residual_Learning_for_Phase_Aware_UAV_Trajectory_Prediction.pdf) | Data-driven LSTM model、Eq.(25–31)输入和分组划分、残差框架、消融 | 17维输入中哪些无法从位姿获得？风、阶段、载荷信息是否给定？物理预测与残差怎样连接？ | 非合作预测后的物理融合讨论；不能直接照搬主表 |
| **Pliska2024** — Towards Safe Mid-Air Drone Interception: Strategies for Tracking & Capture | [作者全文](https://arxiv.org/html/2405.13542v2) | 目标状态估计、IMM与观测模型、跟踪/捕获任务 | 输入传感器是什么？隐状态怎样估计？状态估计指标与轨迹预测指标有何区别？ | 非合作目标、估计—预测边界 |
| **Torrente2021** — Data-Driven MPC for Quadrotors | [作者论文](https://arxiv.org/abs/2102.05773)；[作者PDF](https://rpg.ifi.uzh.ch/docs/RAL21_Torrente.pdf)；[代码](https://github.com/uzh-rpg/data_driven_mpc) | 名义模型、GP残差和MPC连接 | 已知/候选控制输入如何进入预测？学习补偿哪部分误差？ | 自身/受控系统；不能把跟踪误差当预测ADE |
| **Bauersfeld2021 / NeuroBEM** — Hybrid Aerodynamic Quadrotor Model | [官方论文入口](https://www.roboticsproceedings.org/rss17/p042.html)；[已提交PDF](../paper/2021_NeuroBEM_Hybrid_Aerodynamic_Quadrotor_Model.pdf)；[数据说明](https://rpg.ifi.uzh.ch/neuro_bem/Readme.html) | 模型结构、输入量、电机与气动信息、残差 | 为什么需要气动先验？哪些额外输入在非合作目标上不可获得？ | 自身动力学学习；物理+学习分工 |
| **Serrano2024 / PINN吊载** — Physics-Informed Neural Network for Multirotor Slung Load Systems Modeling | [作者全文HTML](https://arxiv.org/html/2405.09428v1)；[已提交PDF](../paper/2024_Physics_Informed_Neural_Network_for_Multirotor_Slung_Load_Systems_Modeling.pdf)；[代码数据](https://github.com/GilSerrano/pinn-air) | §III-B与Fig.2；Eq.(9)四项损失；未来输入 | 解码器用下一步真实控制还是估计控制？slack允许什么失配？ | 自身/受控系统；未来输入边界 |
| **Xie2022** — Efficient and Robust Online Trajectory Prediction for Non-Cooperative Unmanned Aerial Vehicles | [期刊DOI](https://doi.org/10.2514/1.I010997)；[作者学位论文第6章](https://vtechworks.lib.vt.edu/bitstream/handle/10919/98806/Xie_G_D_2020.pdf)；[作者MATLAB代码](https://github.com/GuangruiXieVT/Robust-GPR-based-online-trajectory-prediction-for-UAVs) | 在线GPR、变化检测、数据裁剪；`Trajectory_GUCT.m`入口 | 如何适应机动变化？是否必须显式估计加速度？在线计算预算怎样控制？ | 非合作预测；在线适应性补充。学位论文不视为期刊最终正文 |
| **Perrusquia2024RC / PIRC** — Reservoir Computing for Drone Trajectory Intent Prediction: A Physics Informed Approach | [作者公开PDF](https://dspace.lib.cranfield.ac.uk/bitstream/1826/21253/1/Reservoir_computing_for_drone_trajectory-2024.pdf) | 误差动力学、反馈线性化、稳定性证明、预测更新流程 | “physics informed”指完整刚体动力学，还是误差反馈？如何取得在线反馈标签？ | 物理融合方式比较 |
| **Savitzky1964** — Smoothing and Differentiation of Data by Simplified Least Squares Procedures | [出版社/DOI](https://pubs.acs.org/doi/full/10.1021/ac60214a047) | 局部多项式最小二乘与微分系数 | 中心窗口与末端窗口何时可用？多项式阶数/窗长影响什么？ | 微分基础；本文工程因果版本需单独说明 |
| **Levant1998** — Robust Exact Differentiation via Sliding Mode Technique | [作者公开原文](https://www.tau.ac.il/~levant/dfr.pdf)；[DOI](https://doi.org/10.1016/S0005-1098(97)00209-4) | 有限时间收敛、噪声误差界与正则条件 | 理论“exact”依赖什么假设？离散采样/噪声后仍能声称精确吗？ | 鲁棒实时微分理论 |
| **Rudenko2020** — Human Motion Trajectory Prediction: A Survey | [作者论文](https://arxiv.org/abs/1905.06113) | 分类与应用，略读 | 哪些分类可迁移到无人机？哪些人类交互/意图问题与本文无关？ | 开头领域概述，控制在1–2句 |

## “导数状态无法直接获取，别人怎么办”的可用证据

| 路线 | 文献 | 已核实的处理方式 | 本文不能顺带推断的内容 |
| --- | --- | --- | --- |
| 将速度估计作为预测输入 | VECTOR | 正文§1明确涉及传感器融合估计的位置/速度 | 不能据此称其解决了“仅位姿输入”的同一微分问题 |
| 显式构造离散导数序列 | LIMM | 位置差分生成V/A；各路预测后学习式IMM融合 | 不等于已证明含噪高阶微分准确；本地适配也不等于作者代码 |
| 测量更新与隐状态估计 | Pliska | §II-A明确以目标位置测量更新CV/CA双模型IMM，速度等作为隐状态 | 完整系统还依赖LiDAR检测与自身定位；本项目IMM-P不是完整系统复现 |
| 直接学习观测到未来运动 | Xie在线GPR | 通过在线代理模型预测并适应变化 | 不必强行解释成先恢复真实加速度再积分 |
| 控制条件下传播状态 | PINN吊载 / MPC | 使用系统状态/控制信息，PINN明确给定未来控制 | 不能把额外输入删掉后继续沿用原论文成绩 |

这张表用于写出具体处理机制，避免一句“其他工作都用差分”概括所有文献。

## 补充阅读，不占本周精读额度

- [Uncovering drone intentions using control physics informed machine learning](https://www.nature.com/articles/s44172-024-00179-3)：已有BibTeX `Perrusquia2024Intent`；本次出版社入口访问失败，沿用此前记录，正文未据此展开新细节。
- [Sense and Avoid Based on Visual Pose Estimation for Small UAS](https://par.nsf.gov/servlets/purl/10051493)：`Kang2017`，固定翼姿态辅助案例；本次入口访问失败，不将其当多旋翼直接证据。
- [AeroCast](https://arxiv.org/abs/2606.25122)：`Ullah2026`，此前矩阵列为概率预测预印本；本次未重新核对全文，不作为核心正文证据。
- [ICUAS概率LSTM-IMM官方摘要](https://controls.papercept.net/conferences/conferences/ICUAS26/program/ICUAS26_ContentListWeb_4.html)：`Yu2026`，此前仅摘要级记录，等获取正文后再决定是否复现。

## 每篇只记这8项

1. 任务：自身/合作系统，还是非合作目标？预测什么量、多久？
2. 推理输入：P、R、V、IMU、控制、风、阶段中有哪些？
3. 导数：直接测量、融合估计、数值差分，还是网络隐式建模？
4. 因果性：是否使用未来输入、居中滤波、整条飞行统计或未来补值？
5. 物理：出现在特征、过程模型、积分器、残差，还是损失？
6. 实验：独立飞行划分、窗口、标签来源和指标量纲？
7. 复现：作者代码/数据可得吗？本项目的适配改了什么？
8. 与本文关系：能支持哪一句正文；需要哪个baseline或消融？

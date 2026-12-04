# 我要看的论文题录：34篇、10类

**Windows请先打开根目录`index.html`，可在门户内查阅[完整题录](../../index.html#file=assets%2Fpaper%2FREADING_LIST.html)。**

2026-12-03扩展：在原13篇基础上加入21条跨对象分类阅读项，其中Kang2017从原补充文献纳入核心分类；新增20个BibTeX记录。当前合计34篇，不要求一次读完。

| 分类 | 篇数 | 目录 |
| --- | ---: | --- |
| 经典机动目标与多模型 | 4 | [01_tracking_foundations](noncooperative/01_tracking_foundations/README.md) |
| 弹道/再入目标与物理状态估计 | 4 | [02_ballistic_reentry](noncooperative/02_ballistic_reentry/README.md) |
| 拦截相关目标未来轨迹与概率预测 | 3 | [03_interception_prediction](noncooperative/03_interception_prediction/README.md) |
| 高超声速目标：模式、物理融合、稀疏观测 | 6 | [04_hypersonic](noncooperative/04_hypersonic/README.md) |
| 通用目标：实时微分与几何估计 | 1 | [05_derivative_tracking](noncooperative/05_derivative_tracking/README.md) |
| 固定翼及混合空中目标 | 3 | [06_other_aerial](noncooperative/06_other_aerial/README.md) |
| 多旋翼/非合作无人机预测 | 6 | [07_multirotor_prediction](noncooperative/07_multirotor_prediction/README.md) |
| 自身/受控四旋翼动力学 | 3 | [08_controlled_quadrotor](noncooperative/08_controlled_quadrotor/README.md) |
| 含噪微分基础 | 3 | [09_differentiation](noncooperative/09_differentiation/README.md) |
| 一般运动预测综述 | 1 | [10_general_surveys](noncooperative/10_general_surveys/README.md) |

各子目录包含README和可在Windows双击的`.url`原始来源快捷方式；它们需要联网，不是PDF。已有4篇本地PDF保持原位置，不重复移动；其他30篇提供在线入口，部分可能需要机构权限。本轮没有新增PDF下载。

## 先读哪些

- 导数与隐状态：Singer1970 → Huang2014Reentry → Verma2025。
- 物理与学习：Lu2024PhysNODE、Zang2025DKTP。
- 概率未来与多对象：Schneider2024/2025、Lee2026PRISM。
- 再回到原主线：Tang2025、Nacar2025、vanBreugel2020及原阅读计划。

## 配套文件

- [详细跨对象调研](../docs/noncooperative_target_review_20261203.md)：逐篇解释方法、输入、导数获取方式、证据等级和边界。
- [READING_LIST.md](READING_LIST.md)：可编辑的完整题录；[paper_catalog.json](paper_catalog.json)是生成题录的结构化数据源。
- [原13篇阅读计划](../docs/reading_plan_20261202.md)：保留原12月2日至6日安排；完整清单以34篇分类题录为准。
- [BibTeX](../docs/related_work.bib)：包括核心和补充记录，条目数可能多于题录。
- [中文Related Work](../docs/related_work.md) / [英文Related Work](../docs/related_work_en.md)：已补入跨对象研究，另有LaTeX片段。

## 切换Windows

复制完整仓库或新版阅读ZIP，保留相对目录结构。先解压整个文件夹，再双击`index.html`；不要直接在ZIP预览中打开HTML。阅读无需Linux、ROS或Python。最优化教材和HW3属于其他学习资料，不列入本题录。

本次是公开研究的文献分类与概念比较，不包含武器场景实现或新的baseline实验。

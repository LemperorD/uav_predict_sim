# 无人机轨迹预测数值仿真

## 统一项目门户（GitHub Pages / 离线）

打开 **[项目门户 index.html](index.html)**，可在同一页面检索和阅读项目文档、实验报告、JSON/CSV 数据、图表、预测器 API、配置与源码。GitHub Pages 根地址使用同一个入口，支持文档及小节直达链接和浏览器前进/后退。

- **使用与复现**：环境准备、编译运行、学习模型、统一 benchmark。
- **研究文档与 API**：研究结论、输入条件、算法原理、C++ / Python 接口。
- **实验与数据**：历史报告、复杂机动评测、正式 baseline、图表和轻量统计；不同实验协议分别阅读。
- **文献与引用**：[34 篇分类题录](index.html#file=assets%2Fpaper%2FREADING_LIST.html)、本地 PDF、在线来源、中英文稿与 BibTeX。
- `outputs/` 中的原始数据、权重和逐步预测被 Git 忽略，仅在本地使用；网页不执行 ROS 仿真或训练。

Windows 保留整个仓库目录，双击 `index.html` 即可使用，无需 Python/ROS。API 手册、论文题录、文档和 JSON/CSV 文本已内嵌，图表和 PDF 使用仓库相对路径。阅读包使用同一个门户。

更新资料后，在仓库根目录重新生成并提交 HTML：

```bash
python3 -m pip install -r scripts/portal/requirements.txt
python3 scripts/build_predictor_docs.py  # API 源码改变时先刷新接口参考
python3 scripts/build_project_portal.py
python3 scripts/build_project_portal.py --check
```

生成器扫描 `assets/`、项目模块和脚本，纳入文档、实验统计、图表、配置、接口源码及上游仿真器自有 README；排除构建缓存、第三方库手册、测试源码和 `outputs/`。Markdown 等源文件仍是维护入口，不直接编辑生成的 HTML。更完整的发布与维护说明见[门户维护说明](assets/docs/project_portal.md)。

`python3 scripts/build_reading_pack.py` 会更新题录、重建门户并生成 Windows 阅读包（默认 `outputs/uav_reading_20261203.zip`）。34 篇分类文献中 4 篇已有本地 PDF，其余提供在线入口；每日阅读问题见[阅读计划](assets/docs/reading_plan_20261202.md)。

## 仓库内容索引

| 目录 | 内容 |
| --- | --- |
| `src/predictor/` | 预测器、学习模型、统一benchmark和测试 |
| `scripts/` | 运行、绘图、审计、报告归档与阅读包生成脚本 |
| `assets/paper/` | 论文原文、核心阅读题录；课程资料另有子目录/原文件 |
| `assets/docs/` | 研究梳理、阅读计划、中英文Related Work、BibTeX与实验协议 |
| `assets/plan/` | 历史研究方案与公式映射 |
| `assets/reports/` | 实验报告、图表及可随Git同步的轻量统计摘要 |
| `outputs/` | 本地原始数据、权重与逐步预测；Git忽略，阅读无需此目录 |


当前视觉位姿输入的方法筛选与精度对比见[视觉位姿预测方法与差分精度](assets/docs/视觉位姿预测方法与差分精度.md)。需要外部速度观测的原IMM配置不属于直接接入方案；历史实验与配置仅供追溯。

生成运动轨迹，通过引用的运动学仿真器输出里程计，加入观测噪声后执行 Pose-KF / KF / IMM / 混合学习 / 纯学习轨迹预测，并通过 Pangolin 实时显示轨迹与误差曲线。

- [预测器原理与 API](index.html#file=assets%2Fdocs%2Fpredictors.html)
- [现有研究材料与结论梳理](assets/docs/research_inventory_20261202.md)
- [跨对象非合作目标详细调研](assets/docs/noncooperative_target_review_20261203.md)
- [原13篇入门文献与阅读安排](assets/docs/reading_plan_20261202.md)
- [Related Work 中文正文](assets/docs/related_work.md) / [English draft](assets/docs/related_work_en.md) / [BibTeX](assets/docs/related_work.bib)
- [九项baseline统一训练与评测](src/predictor/learning/BENCHMARK_README.md) / [正式报告](assets/reports/20261202-baseline-formal.md)
- [复杂轨迹传统baseline复现与数据生成](src/predictor/learning/BENCHMARK_README.md#2026-12-03复杂轨迹传统方法复现)：八类机动、固定历史主表与RLS连续运行对照。
- [复杂轨迹传统方法评测报告](assets/reports/20261203-classical-complex.md)：七项固定历史对照、三项连续动力学对照及独立审计。
- [Baseline 选择与统一实验协议](assets/docs/baseline_protocol.md)
- [文献来源、输入条件与代码映射](assets/docs/related_work_matrix.md)
- [编译、运行与结果说明](src/predictor/README.md)
- [数值仿真配置](src/predictor/config/simulation.yaml)
- [Pangolin 显示配置](src/predictor/config/visualization.yaml)
- [LSTM / Transformer 因果微分与稳定性实验](src/predictor/learning/DIFFERENTIATION_README.md)
- [比推力、比力矩在线估计与动力学预测](src/predictor/learning/DYNAMICS_README.md)
- [位姿观测与动力学融合的混合预测](src/predictor/learning/HYBRID_README.md)
- [Transformer-LSTM / LIMM 论文复现、训练和推理](src/predictor/learning/README.md)

在工作区完成编译后执行 `scripts/run_simulation.sh`。每轮运行前，在数值配置中设置新的 `output_dir`。

学习预测器归入 `src/predictor/learning`，与其他方法共用启动、Pangolin、CSV 和指标输出：

```bash
scripts/run_simulation.sh --config src/predictor/config/hybrid.yaml  # 混合学习
scripts/run_simulation.sh --config src/predictor/config/gru.yaml     # 纯学习
scripts/run_simulation.sh --config src/predictor/config/limm.yaml
scripts/run_simulation.sh --config src/predictor/config/learned_ca.yaml
```

首次使用按[学习依赖与权重配置](src/predictor/learning/README.md)准备环境；示例权重来自已有实验，不随仓库分发。
配置 `learning_python`、`learning_checkpoint` 和新的 `output_dir`；无窗口运行加 `--headless`。

可用 `--output-dir outputs/my_new_run` 指定新一轮输出，无需编辑 YAML。

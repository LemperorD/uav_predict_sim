# 无人机轨迹预测数值仿真

## Windows 读论文，从这里开始

**双击仓库根目录 [START_HERE.html](START_HERE.html)，进入[我要看的论文题录（34篇、10类）](assets/paper/READING_LIST.html)。**
新增弹道/再入、高超声速、拦截相关预测、固定翼和混合空中目标，详见[分类目录](assets/paper/noncooperative/README.md)。
题录对应的可编辑文件是 [READING_LIST.md](assets/paper/READING_LIST.md)；每日安排与阅读问题见[本周阅读计划](assets/docs/reading_plan_20261202.md)。

- **论文题录**：要读哪些论文、完整题名、优先级、PDF/在线入口。
- **Related Work中英文稿**：论文正文草稿，位于`assets/docs/related_work*.md`。
- **BibTeX引用库**：`assets/docs/related_work.bib`，可导入文献管理软件。
- 34篇分类文献中4篇已有本地PDF、30篇提供联网阅读入口；阅读不需要Python/ROS。
- 复制到Windows时保留整个目录结构；便携包解压后也从`START_HERE.html`进入。用`python3 scripts/build_reading_pack.py`重新生成阅读包（输出到`outputs/uav_reading_20261203.zip`）。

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

- [离线 HTML：所有预测器原理与 API](assets/docs/predictors.html)
- [现有研究材料与结论梳理](assets/docs/research_inventory_20261202.md)
- [跨对象非合作目标详细调研](assets/docs/noncooperative_target_review_20261203.md)
- [原13篇入门文献与阅读安排](assets/docs/reading_plan_20261202.md)
- [Related Work 中文正文](assets/docs/related_work.md) / [English draft](assets/docs/related_work_en.md) / [BibTeX](assets/docs/related_work.bib)
- [九项baseline统一训练与评测](src/predictor/learning/BENCHMARK_README.md) / [正式报告](assets/reports/20261202-baseline-formal.md)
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

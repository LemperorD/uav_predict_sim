# 拦截相关文献：目标未来轨迹与概率预测

[返回门户题录](../../../../index.html#file=assets%2Fpaper%2FREADING_LIST.html)

## Satir2021 — Nonlinear Model Based Guidance with Deep Learning Based Target Trajectory Prediction Against Aerial Agile Attack Patterns

Satir, A. Sadik; Demir, Umut; Sever, Gulay Goktas; Ure, N. Kemal；2021；American Control Conference / author arXiv version。

**方法**：利用LSTM学习模拟机动模式，作为下游预测控制的信息来源。

**输入**：模拟机动序列；观测噪声及可用状态需阅读全文核对。

**导数**：研究包含目标加速度预测，但不能默认等于从含噪位置恢复当前加速度。

**证据**：作者预印本摘要与ACC接收说明核对

**边界**：主要下游指标包含脱靶量；不与本文ADE/FDE直接混合。

[在统一题录中阅读](../../../../index.html#file=assets%2Fpaper%2FREADING_LIST.html&anchor=Satir2021) · [原始来源](https://arxiv.org/abs/2104.02491)

## Schneider2024 — Trajectory Prediction for Missile Targets: A Probabilistic Approach Using Machine Learning

Schneider, Marc; Loureiro, Renato; Cunis, Torbjørn; Fichter, Walter；2024；Proceedings of the CEAS EuroGNC Conference。

**方法**：用条件归一化流学习目标未来位置的概率分布，显式保留随机机动的不确定性。

**输入**：预测时间与描述目标动态的条件参数。

**导数**：重点不是数值微分；需要核对条件状态和参数的获取方式。

**证据**：会议官方摘要、作者信息与BibTeX核对

**边界**：包含随机、确定性和弹道目标的模拟概念验证；不是只给位置即可适用的保证。

[在统一题录中阅读](../../../../index.html#file=assets%2Fpaper%2FREADING_LIST.html&anchor=Schneider2024) · [原始来源](https://eurognc.ceas.org/archive/EuroGNC2024/html/CEAS-GNC-2024-103.html)

## Schneider2025 — Virtual Target Trajectory Prediction for Stochastic Targets

Schneider, Marc; Loureiro, Renato; Cunis, Torbjørn; Fichter, Walter；2025；Journal of Guidance, Control, and Dynamics / author arXiv version。

**方法**：预测未来位置分布，并用代表性轨迹表达多种可能未来。

**输入**：初始状态和动态参数等条件；来自轨迹数据训练。

**导数**：不直接解决含噪位姿到高阶导数的统一恢复问题。

**证据**：作者摘要与方法引言核对；arXiv注明2025-11-24期刊在线发表

**边界**：与2024会议工作是相关研究线，不能当作两个完全独立的技术家族。

[在统一题录中阅读](../../../../index.html#file=assets%2Fpaper%2FREADING_LIST.html&anchor=Schneider2025) · [原始来源](https://arxiv.org/html/2504.01851v2)

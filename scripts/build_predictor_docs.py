#!/usr/bin/env python3
"""Build a portable offline HTML reference from the checked-in predictor sources."""
import argparse
import ast
import base64
import hashlib
from html import escape
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def table(headers, rows):
    return (
        '<div class="table-wrap"><table><thead><tr>'
        + "".join("<th>" + escape(str(x)) + "</th>" for x in headers)
        + "</tr></thead><tbody>"
        + "".join(
            "<tr>" + "".join("<td>" + escape(str(v)) + "</td>" for v in row) + "</tr>"
            for row in rows
        )
        + "</tbody></table></div>"
    )


def code(value):
    return "<pre><code>" + escape(value.strip()) + "</code></pre>"


def config_table(path, name):
    tree = ast.parse((ROOT / path).read_text())
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == name)
    rows = [
        (
            n.target.id,
            ast.unparse(n.annotation),
            ast.unparse(n.value) if n.value else "必填",
        )
        for n in cls.body
        if isinstance(n, ast.AnnAssign)
    ]
    return table(["参数", "类型", "当前默认值"], rows)


def api_table(path):
    text = (ROOT / path).read_text()
    tree = ast.parse(text)
    rows = []
    for node in tree.body:
        if isinstance(node, ast.FunctionDef) and not node.name.startswith("_"):
            rows.append(
                (
                    node.name + "(" + ast.unparse(node.args) + ")",
                    (ast.get_docstring(node) or "—").split("\n")[0],
                    node.lineno,
                )
            )
        if isinstance(node, ast.ClassDef):
            for f in node.body:
                if isinstance(f, ast.FunctionDef) and (
                    not f.name.startswith("_")
                    or f.name in ("__init__", "__call__", "__getitem__")
                ):
                    rows.append(
                        (
                            node.name
                            + "."
                            + f.name
                            + (
                                " [property]"
                                if any(
                                    isinstance(d, ast.Name) and d.id == "property"
                                    for d in f.decorator_list
                                )
                                else "(" + ast.unparse(f.args) + ")"
                            ),
                            (ast.get_docstring(f) or "—").split("\n")[0],
                            f.lineno,
                        )
                    )
    return (
        '<p class="source">'
        + escape(path)
        + " · SHA256 "
        + hashlib.sha256(text.encode()).hexdigest()[:16]
        + "</p>"
        + table(["API（源码签名）", "职责 / 源码说明", "行"], rows)
    )


def build(destination):
    sections = []

    def add(key, title, body):
        sections.append((key, title, body))

    add(
        "start",
        "预测器总览与接入选择",
        """<p>这份文档直接对应当前仓库实现。正文、公式、API、图表与样式均内嵌，可将单个 HTML 文件复制到无网络设备阅读。外部文献链接仅作可选参考，不参与页面渲染。</p><div class="notice">统一约定：世界 Z 向上；位置 m、速度 m/s、加速度 m/s²、角度 rad、时间 s；R 从机体系到世界系。Python 位姿数组采用 wxyz，Eigen 构造函数为 Quaterniond(w,x,y,z)，其 coeffs() 内部顺序为 xyzw。当前 fake_drone 的 twist.angular 存放加速度，不能作为真实角速度观测。</div>"""
        + table(
            ["预测器 / 模块", "观测输入", "输出 / 用途", "接入方式"],
            [
                ("KF（kf）", "位置", "六状态位置/速度KF，CV预测", "C++工厂 / 原ROS / Pangolin"),
                (
                    "Pose-KF（pose_kf）",
                    "位置+姿态",
                    "等重力推力假设下的位置预测",
                    "C++工厂 / 原ROS / Pangolin",
                ),
                (
                    "IMM",
                    "位置+速度；姿态可选",
                    "CV/CA/body_velocity/pose_kf假设混合",
                    "C++工厂 / 原ROS / Pangolin",
                ),
                (
                    "DifferentialForecaster",
                    "历史位置",
                    "P/V/A三路未来序列",
                    "Python nn.Module，LIMM上游",
                ),
                ("LIMM", "历史位置", "学习式IMM融合速度并积分位置", "Python / 独立ROS"),
                ("GRUPosition / GRU", "位置 / 位姿历史", "直接预测位置修正", "uav_hybrid.Forecaster"),
                ("Hybrid / HybridNoReg", "位姿历史", "隐含推力/角速度/残差积分", "Python / 独立ROS"),
                ("DynamicsEstimator", "位置+姿态", "比推力、旋转输入、关联和未来位姿", "Python / 独立ROS"),
                (
                    "NeuralDifferentiator（本轮实验）",
                    "仅历史位姿",
                    "当前v/a/omega/alpha及平滑位姿",
                    "Python，差分前端，不等同于未来控制预测",
                ),
            ],
        ),
    )
    add(
        "contracts",
        "C++统一接口、诊断与工厂",
        "<p>公共接口只返回位置序列，具体状态维度留在各算法内部；diagnostics()是独立可选接口。predict()不能推进滤波状态，但可以更新最近一次预测的诊断缓存。</p>"
        + code(
            """#include "predictor/factory.hpp"
predictor::Settings imm_settings;
predictor::PoseKFSettings pose_settings;
auto model = predictor::makePredictor("pose_kf", imm_settings, true, pose_settings);
predictor::Observation o;
o.timestamp = 1.0;
o.position = Eigen::Vector3d(0, 0, 2);
o.orientation = Eigen::Quaterniond::Identity();
model->update(o);
auto future = model->predict(0.1, 20); // t+.1 ... t+2，恰好20个XYZ
model->reset();"""
        )
        + table(
            ["API / 字段", "语义"],
            [
                ("Observation.timestamp / position", "必须有限，时间严格递增；validate()仅检查公共必需字段"),
                ("velocity / acceleration", "可选世界系三维观测；使用与否由算法决定"),
                ("orientation / angular_velocity", "可选机体到世界四元数 / 机体系角速度"),
                ("Predictor::update(const Observation&)", "消费一个当前观测；不接收未来标签"),
                (
                    "Predictor::predict(double step,int count) const",
                    "step>0且有限，count为1…10000；首次更新前抛错；不包含当前点",
                ),
                ("Predictor::reset()", "清空状态和历史；重新接收观测"),
                (
                    "DiagnosticsProvider::diagnostics() const",
                    "可选position/velocity/orientation、协方差、模型概率及预测终点协方差；缺失用NaN/nullopt",
                ),
                (
                    "makePredictor(algorithm,imm_settings={},use_attitude=true,pose_settings={})",
                    "名称imm、pose_kf、kf；pose_kf且use_attitude=false会报错",
                ),
            ],
        ),
    )
    add(
        "kf",
        "KF与Pose-KF：六状态位置/速度滤波",
        """<p>状态 x=[p,v]，只用位置测量作Kalman校正。Pose-KF将姿态作为外部输入，不滤波姿态，也不估计力矩。</p>"""
        + code(
            """a = world_up_sign * g * (R e3 - e3)   # pose_kf，假设T/m=g
p_next = p + dt*v                       # 前向Euler，无 .5*dt²*a
v_next = v + dt*a
P_next = F P Fᵀ + diag(sigma_q * gamma²)
gamma = [1,1,1, 1+dt*world_up_sign*(R e3)]
# kf关闭姿态输入，a=0，gamma=ones(6)
# 位置观测H=[I,0]，测量噪声sigma_r*I，Joseph更新"""
        )
        + table(
            ["配置", "默认值 / 注意"],
            [
                ("PoseKFSettings.process_variance", ".01，方差而非标准差；每次传播注入，具有采样率依赖"),
                ("measurement_variance", ".1，位置测量方差"),
                ("gravity / world_up_sign", "9.81 / +1；fake_drone为9.8，注意实验配置"),
                ("PoseKF(settings={},use_attitude=true)", "注册名pose_kf；false对应kf"),
                (
                    "update / predict / reset / diagnostics",
                    "同公共接口；忽略传入速度、加速度与角速度；预测保持最新姿态",
                ),
            ],
        )
        + """<p class="source">src/predictor/include/predictor/Pose-KF.hpp · src/predictor/src/Pose-KF.cpp</p><p>局限：同姿态不能唯一确定推力大小；悬停/垂直机动仅靠姿态无法区分推力变化。此实现没有比推力估计状态。</p>""",
    )
    add(
        "imm",
        "IMM与四种运动假设",
        """<p>IMM在同一15维误差状态[p,v,a,delta_theta,omega]上混合模型；姿态均值在SO(3)迭代计算，并运输姿态误差协方差。每轮执行交互混合→模型传播→测量校正→似然更新模型权重→混合输出。</p>"""
        + code(
            """prior_j = sum_i(weight_i * transition_ij)
mixing_ij = weight_i * transition_ij / prior_j
weight_j_new ∝ likelihood_j * prior_j
P_mix = sum_i mixing_ij * (P_i + mean_difference_i*mean_difference_iᵀ)"""
        )
        + table(
            ["假设名", "传播原理 / 过程噪声"],
            [
                ("cv", "p+=v*dt，a归零；积分白加速度噪声"),
                ("ca", "p+=v*dt+.5*a*dt²，v+=a*dt；积分白jerk噪声"),
                ("body_velocity", "机体系速度恒定，世界系速度随姿态旋转；用SO(3)积分的解析圆弧更新位置"),
                ("pose_kf", "当前滤波姿态给出a=s*g*(R e3-e3)；位置用Euler、速度加a*dt；继承IMM公共测量校正"),
                ("全部模型", "R_next=R Exp(omega*dt)，公共姿态和角速度误差状态，可选角速度测量"),
            ],
        )
        + table(
            ["API / 配置", "说明"],
            [
                (
                    "ImmPredictor(Settings={},use_attitude=true)",
                    "继承Predictor；update必须提供有限的position和velocity；启用姿态时必须有有效四元数",
                ),
                ("Settings.models", "默认[cv,ca]；非空不重复；支持自定义不可变MotionModel"),
                (
                    "Settings.transition / initial_probability",
                    "可选NxN行随机矩阵（源→目标）/初始概率；默认stay_probability=.98",
                ),
                ("Settings.position_std / velocity_std", ".15 / .1"),
                ("Settings.attitude_std / angular_velocity_std", ".05 / .1"),
                (
                    "cv_accel_density / ca_jerk_density / angular_accel_density",
                    ".3 / 1.0 / .3",
                ),
                (
                    "pose_accel_density / pose_gravity / pose_world_up_sign",
                    ".3 / 9.81 / +1",
                ),
                ("Imm::update(measurement,dt)", "底层数值引擎；measurement=[p,v]"),
                (
                    "Imm::update(measurement,orientation,dt,angular_velocity=nullopt)",
                    "带姿态的底层更新",
                ),
                (
                    "Imm::forecast(step,count) / estimate()",
                    "返回完整Estimate；应用层使用ImmPredictor以隐藏内部状态",
                ),
                (
                    "MotionModel::name / propagate / processNoise",
                    "自定义模型必须不可变，forecast拷贝共享模型对象",
                ),
            ],
        )
        + """<p class="notice">IMM的pose_kf是假设模型；独立PoseKF则是六状态滤波器。二者状态、更新和概率结构不同，不能视为同一个实验对象。</p>""",
    )
    add(
        "limm",
        "差分Transformer/LSTM与学习式IMM（LIMM）",
        """<p>上游先由历史位置作一阶、二阶差分，构造P/V/A三路序列。每一路独立归一化与预测，再转换到公共速度空间。Transformer使用编码器/因果解码器；transformer_lstm在解码后接LSTM输出层；lstm为堆叠LSTM基线。</p>"""
        + code(
            """v_hist = diff(p_hist)/dt
a_hist = diff(v_hist)/dt
v_from_P = diff(concat(last_p, predicted_P))/dt
v_from_A = last_observed_difference_velocity + cumsum(predicted_A)*dt
# 三路未来速度作为学习式IMM的代理观测，不是真实未来传感器读数"""
        )
        + """<p>LIMM以LSTM编码对齐的历史P/V/A，递归头输出状态、过程噪声Q和代理测量噪声R；Cholesky参数化保证协方差正定。每个预测步有可学习的行softmax转移矩阵；执行混合、Kalman/Joseph更新、似然权重和速度积分。两阶段训练：先上游，再冻结上游训练融合。</p><div class="notice">现有“差分Transformer-LSTM”是对差分序列做未来预测；它的历史V/A仍是普通差分。本轮新NeuralDifferentiator才是用神经网络估计当前导数，不能混为同一方法。</div>"""
        + config_table("learning/uav_limm/config.py", "ModelConfig")
        + code(
            """from uav_limm.config import ModelConfig
from uav_limm.training import load_checkpoint
from uav_limm.runtime import StreamingPredictor
model, payload = load_checkpoint("outputs/run/model.pt", device="cpu")
stream = StreamingPredictor(model)
stream.update(timestamp, xyz)  # 必须与checkpoint.dt一致，默认容差5%
if stream.ready:
    xyz_future = stream.predict() # [horizon,3]，世界坐标
# 模型张量API：model(history[B,observation,3]) -> dict
# LIMM: positions[B,H,3], velocities[B,H,3], probabilities[B,H,3], velocity_covariance[B,H,3,3]
# DifferentialForecaster: positions/velocities[B,H,mode=3,xyz=3]"""
        )
        + """<p>StreamingPredictor不自动降采样；采样抖动超限直接报错，缺测后由调用者reset。离线resample_csv用双侧日志插值，因此不等同于实时到达采样。ExtendedMaxAbs仅从训练集拟合基础尺度，并结合当前历史扩展，不读取测试未来。</p>"""
        + code(
            """export PYTHONPATH="$PWD/learning${PYTHONPATH:+:$PYTHONPATH}"
.venv-limm/bin/python -m uav_limm.cli train --data outputs/data --output outputs/run \
  --backbone transformer_lstm --upstream-epochs 50 --fusion-epochs 50
.venv-limm/bin/python -m uav_limm.cli evaluate --checkpoint outputs/run/model.pt \
  --data outputs/data/test --output outputs/run/evaluation.json
# ROS：python -m uav_limm.ros_node --ros-args -p checkpoint:=/absolute/model.pt"""
        )
        + """<p>这是论文方法级实现；缺少作者原数据/权重，不能据合成数据宣称复现论文表格精度。CLI参数以 --help 为准。</p>""",
    )
    add(
        "hybrid",
        "GRU位置/位姿预测与Hybrid",
        """<p>历史位姿先转换成相对位置与旋转矩阵前两列，避免q/−q跳变；末尾fit_points个位置作因果二次最小二乘，估计当前p/v/a，再投影得到c0。GRUPosition将姿态特征置零；GRU使用完整位姿；二者以CV跳连加位置修正。</p>"""
        + code(
            """GRU: p_future = p0 + t*v0 + .5*t²*network_correction
Hybrid: c = max_thrust * sigmoid(logit(c0/max_thrust) + head_c)
        omega = max_rate * tanh(head_omega)
        residual = max_residual * tanh(head_residual)
        a = c*R_mid*e3 - g*e3 + residual
        p += dt*v + .5*dt²*a; v += dt*a
        R_next = R Exp(dt*omega)"""
        )
        + """<p>Hybrid预测未来每步推力、角速度和世界加速度残差，采用SO(3)中点姿态积分。损失是位置MSE加残差/jerk正则；HybridNoReg使用同结构但关闭正则。它没有惯量与力矩状态，潜在输入与残差不能唯一物理解释。</p>"""
        + config_table("learning/uav_hybrid/model.py", "Config")
        + code(
            """from uav_hybrid.model import Config, Forecaster, load_model, objective, baselines
model = Forecaster(Config(), kind="hybrid") # 或gru / gru_position
output = model(history) # history[B,20,7]，xyz+wxyz
loss = objective(output, future_xyz, regularization=.01, dt=.1)
# hybrid输出position/velocity/acceleration[B,H,3]，rotation[B,H,3,3]，thrust[B,H]，rate/residual[B,H,3]
from uav_hybrid.runtime import StreamingPredictor
stream = StreamingPredictor.from_checkpoint("outputs/run/Hybrid_11.pt")
sampled = stream.update(timestamp, xyz, wxyz)
if sampled and stream.ready:
    xyz_future = stream.predict()"""
        )
        + """<p>Hybrid运行时取每个dt格点后首条到达观测，默认允许20%dt迟到；超限重新预热。predict()返回位置；ROS Path姿态是单位四元数占位。离线baselines()的CV、CA、PoseGravity、PoseThrust共用拟合状态，不能等同于生产C++ Pose-KF。</p>"""
        + code(
            """python -m uav_hybrid.experiment generate --data outputs/hybrid_data
python -m uav_hybrid.experiment run --data outputs/hybrid_data --output outputs/hybrid_run --epochs 120
python -m uav_hybrid.ros_node --ros-args -p checkpoint:=/absolute/Hybrid_11.pt"""
        ),
    )
    add(
        "dynamics",
        "比推力/旋转输入EKF与在线关联",
        """<p>16维误差状态为[p,v,delta_theta,omega,c,u]。位姿观测更新，输入随机游走；Joseph协方差更新与右姿态误差重置。小步中点积分，无风阻项。</p>"""
        + code(
            """a = c R e3 - g e3                 # c=T/m
alpha = u - J⁻¹(omega × J omega)  # 已知惯量比：u=J⁻¹tau
alpha = u                        # 未知惯量：u=等效角加速度
z = [c-g,u_x,u_y,u_z]
z[k+1] = A z[k]                  # RLS VAR(1)，预测采用奇异值≤1的收缩矩阵"""
        )
        + """<div class="notice">未知任意力矩与未知惯量不能仅由位姿同时唯一辨识。给定惯量比例才能条件估计J⁻¹tau；若把比力矩定义为tau/m，还需J/m。A只是潜在输入的预测时间关联，不是旋翼物理参数或因果关系。</div>"""
        + config_table("learning/uav_dynamics/estimator.py", "Config")
        + code(
            """from uav_dynamics import Config, DynamicsEstimator
model = DynamicsEstimator(Config())
# 已知对角惯量比例可传 Config(inertia_ratio=(1.,1.15,1.8))
ready = model.update(timestamp, xyz, wxyz)
if ready:
    state = model.estimate()
    future = model.predict(step=.1, count=20, mode="identified")
    # position[20,3], quaternion[20,4]，从t+.1开始
# estimate(): timestamp,position,velocity,quaternion,omega,specific_thrust,
# rotational_input,angular_acceleration,rotational_input_kind,input_std,relation,relation_samples"""
        )
        + table(
            ["预测模式", "含义"],
            [
                ("identified", "RLS未来输入；关联样本少于20时恒输入"),
                ("constant", "保持当前比推力和旋转输入"),
                ("zero_torque", "u=0；未知惯量时是零等效角加速度；已知惯量仍保留陀螺耦合"),
                ("CV / CA", "同估计状态的恒速度/恒世界加速度位置对照；其姿态输出不保证与平移联合满足动力学"),
            ],
        )
        + """<p>时间逆序、无效输入、零四元数抛ValueError；间隔大于max_gap自动重置EKF与关联并预热。predict最大60秒、count≤10000；标准差是当前局部滤波近似，未作置信区间校准。默认强平滑在快速机动中可产生约.8秒滞后，计算耗时短不代表动态无滞后。</p>"""
        + code(
            """python -m uav_dynamics.experiment run --output outputs/dynamics_run
python -m uav_dynamics.experiment evaluate --samples outputs/sim/samples.csv --output outputs/replay
python -m uav_dynamics.ros_node --ros-args -p observation_topic:=/measurement_pose \
  -p prediction_topic:=/dynamics/prediction
# /dynamics/estimated_inputs: String JSON，带输入类型、标准差、A和关联样本数"""
        ),
    )
    add(
        "ros",
        "ROS话题、CSV与采样约定",
        table(
            ["组件", "输入 / 输出", "关键约束"],
            [
                (
                    "原predictor_node",
                    "odometry/measurement → prediction Path + diagnostics",
                    "C++工厂；Path仅XYZ，姿态占位；设置prediction_algorithm",
                ),
                ("LIMM独立节点", "位置观测 → 学习模型Path", "checkpoint的dt与窗口必须匹配"),
                (
                    "Hybrid独立节点",
                    "/measurement_pose Odometry → /hybrid/prediction",
                    "只读含噪位姿；占位姿态；observations_csv可用于严格输入重放",
                ),
                (
                    "Dynamics独立节点",
                    "/measurement_pose → /dynamics/prediction + /dynamics/estimated_inputs",
                    "预测Path含真实预测四元数；CSV拒绝覆盖；frame改变重置",
                ),
                (
                    "samples.csv",
                    "t,measurement_x/y/z,measurement_qw/qx/qy/qz，truth_x/y/z用于评分",
                    "每个文件一条连续飞行；不要混入predictions.csv；twist.angular不能当角速度",
                ),
                ("误差指标", "ADE/FDE是欧氏距离均值；RMSE是平方误差均值开根号", "不同起点、采样、时域或测量输入的方法不可直接横向比较"),
            ],
        )
        + """<p>Python模块尚未加入C++工厂/Pangolin算法菜单。各独立节点输出不计入原C++ metrics.json；使用各模块的单独评分入口。</p>""",
    )
    neural = ROOT / "learning/uav_differentiation/model.py"
    if neural.exists():
        add(
            "neural",
            "学习式因果微分：LSTM与Transformer",
            """<p>NeuralDifferentiator 从固定长度的<strong>已到达历史位姿窗口</strong>估计窗口末端导数。它学习噪声下的轨迹先验，属于监督式导数估计，不是自动微分，也没有先取得真实未来再作中心差分。Transformer不属于循环网络；本实现比较两类结构。</p><p>输入位置相对最新观测平移，姿态用相对SO(3)对数；输出平滑当前位姿修正、v/a/omega/alpha。训练标签来自独立生成器，推理不需要标签。LSTM最后隐藏状态与Transformer末端token均只访问窗口内历史。模型中的多项式残差跳连保留可解释导数基线。</p>"""
            + config_table("learning/uav_differentiation/model.py", "Config")
            + code(
                """from uav_differentiation.runtime import StreamingDifferentiator
stream = StreamingDifferentiator.from_checkpoint("outputs/diff_run/LSTM_11.pt")
if stream.update(timestamp, xyz, wxyz) and stream.ready:
    state = stream.estimate()  # 当前p/R/v/a/omega/alpha、比推力投影
# 不是未来控制预测器；未来位姿实验在同一起点将当前估计输入动力学积分
python -m uav_differentiation.experiment generate --data outputs/diff_data
python -m uav_differentiation.experiment run --data outputs/diff_data --output outputs/diff_run"""
            )
            + """<p>必须同时看导数RMSE、误差增量抖动、相位滞后、幅值比和下游预测。恒零输出很平滑但不准确；离线居中平滑会读取未来，不能作为同延迟实时基线。仅训练/验证集选模型，按整条独立轨迹划分，测试集只作最终评分。</p>""",
        )
    results_path = ROOT / "assets/reports/20261201-neural-differentiation-results.json"
    if results_path.exists():
        results = json.loads(results_path.read_text())
        content = "<p>32条训练、8条验证、8条独立测试、8条频率偏移飞行，每条20秒、50 Hz。神经网络使用过去51帧（1秒）、hidden=32、1层、种子11/22/33；预测当前导数。位置噪声每轴.08–.20m、姿态.025–.07rad。训练频率.2–1.2rad/s，高频测试1.4–2.0rad/s；静态场景没有相同频移。</p>"
        content += '<div class="notice">神经网络显著优于直接差分，但没有全面优于EKF或线性回归。Transformer高频角加速度RMSE约.843rad/s²，低于EKF的1.258；同时幅值比仅.365，存在明显动态压缩。不能将曲线平滑、近零参考延迟直接视为真实动态恢复。</div>'
        labels = {
            "RawDifference": "原始差分",
            "Polynomial": "51帧三次多项式",
            "PolynomialValidated": "验证选窗多项式",
            "EKF": "动力学EKF",
            "LinearRidge": "监督线性回归",
            "LSTM": "LSTM",
            "TRANSFORMER": "Transformer",
        }
        for split, title in [("test", "独立同分布测试"), ("ood", "高频偏移测试")]:
            rows = []
            keys = [
                "acceleration_RMSE",
                "alpha_RMSE",
                "alpha_error_increment_RMS",
                "alpha_lag_seconds",
                "alpha_amplitude_ratio",
                "dynamics_FDE_1s",
            ]
            for name, label in labels.items():
                metrics = results["summary"][split][name]
                rows.append([label] + [f"{metrics[k]['mean']:.4f}" for k in keys])
            content += (
                "<h3>"
                + title
                + "</h3>"
                + table(
                    [
                        "方法",
                        "a RMSE (m/s²)",
                        "alpha RMSE (rad/s²)",
                        "alpha误差增量RMS",
                        "参考延迟(s)",
                        "alpha幅值比",
                        "1s动力学FDE(m)",
                    ],
                    rows,
                )
            )
        content += "<p>误差增量RMS定义为相邻时刻导数误差之差的RMS；参考延迟仅在[0,1]秒扫描，不作预测补偿，低幅值/错误形状可能让延迟诊断失真。幅值比1为理想、低于1表示压缩。统计先按飞行计算再平均；网络结果再对三个训练种子平均，种子标准差不代表独立测试集置信区间。</p><p>多项式滤波由验证集在31/51/81/101帧、2/3阶中选出81帧二次拟合（1.6秒历史），历史长度与网络不同；线性回归使用相同51帧输入和训练标签。下游预测共享当前多项式p/R，替换各自v/a/omega/alpha，使用恒比推力和恒等效角加速度外推1秒，并非训练的未来控制模型。</p>"
        for filename, alt in [
            ("20261201-neural-differentiation.png", "神经微分误差抖动滞后及预测"),
            ("20261201-neural-differentiation_traces.png", "高频飞行导数曲线和幅值压缩"),
        ]:
            path = ROOT / "assets/reports" / filename
            if path.exists():
                uri = (
                    "data:image/png;base64,"
                    + base64.b64encode(path.read_bytes()).decode()
                )
                content += f'<img loading="lazy" src="{uri}" alt="{alt}">'
        content += code(
            """# 从已有含噪位姿CSV导出稳定差分数据（不读取truth/速度列）
python -m uav_differentiation.replay --checkpoint outputs/run/TRANSFORMER_11.pt \
  --samples outputs/sim/samples.csv --output outputs/differentiated
# 输出 derivatives.csv + metadata.json；可传 --inertia-ratio 1 1.15 1.8 条件估计比力矩"""
        )
        add("new-results", "本轮神经微分实验结果", content)

    image_path = ROOT / "assets/reports/20261130-dynamics-analysis.png"
    if image_path.exists():
        uri = (
            "data:image/png;base64,"
            + base64.b64encode(image_path.read_bytes()).decode()
        )
        add(
            "results",
            "已有动力学实验：收益与限制",
            """<p>6场景×3个噪声种子；同场景复用真值轨迹，只变化观测噪声。2秒FDE：恒输入2.175m、在线关联2.041m、共享状态CA1.928m；关联比恒输入改善6.1%，尚未超过CA。快速机动受到估计滞后影响，推力阶跃受到无截距均值回归模型影响。</p>"""
            + f'<img loading="lazy" src="{uri}" alt="各场景预测与ROS回放比较">',
        )
    modules = [
        "learning/uav_limm/config.py",
        "learning/uav_limm/backbones.py",
        "learning/uav_limm/normalization.py",
        "learning/uav_limm/model.py",
        "learning/uav_limm/limm.py",
        "learning/uav_limm/imm.py",
        "learning/uav_limm/runtime.py",
        "learning/uav_limm/data.py",
        "learning/uav_limm/training.py",
        "learning/uav_hybrid/model.py",
        "learning/uav_hybrid/runtime.py",
        "learning/uav_hybrid/data.py",
        "learning/uav_dynamics/estimator.py",
        "learning/uav_dynamics/experiment.py",
        "learning/uav_dynamics/geometry.py",
    ]
    if neural.exists():
        modules += [
            "learning/uav_differentiation/model.py",
            "learning/uav_differentiation/runtime.py",
            "learning/uav_differentiation/data.py",
            "learning/uav_differentiation/experiment.py",
            "learning/uav_differentiation/replay.py",
        ]
    add(
        "api",
        "Python API源码索引",
        "<p>签名与默认值从当前源码AST生成；具体张量形状与语义见对应章节。下划线私有方法不列入公共接口。模块使用独立Config，不要混传。</p>"
        + "".join(api_table(p) for p in modules),
    )
    add(
        "validation",
        "验证、扩展与资料",
        """<p>添加C++预测器：实现Predictor的update/predict/reset，在工厂注册名称；如需可视化诊断，再实现DiagnosticsProvider。添加Python模型：保证训练与运行时的采样、坐标、四元数顺序和模型配置一致，记录训练来源和权重。</p>"""
        + code(
            """OPENBLAS_NUM_THREADS=1 .venv-limm/bin/python -m pytest learning/tests -q
ctest --test-dir build/predictor --output-on-failure
source /opt/ros/humble/setup.bash
ROS_LOG_DIR=/tmp/dynamics_ros_logs PYTHONNOUSERSITE=1 ROS_DOMAIN_ID=96 ROS_LOCALHOST_ONLY=1 \
  /usr/bin/python3 learning/tests/dynamics_ros_smoke.py
# 重新生成本离线文档：python3 scripts/build_predictor_docs.py"""
        )
        + """<p>参考：<a href="https://arxiv.org/html/1003.2005v4#S2">Lee等：四旋翼刚体动力学</a>；<a href="https://docs.pytorch.org/docs/stable/generated/torch.nn.LSTM.html">PyTorch LSTM</a>；<a href="https://docs.pytorch.org/docs/stable/generated/torch.nn.TransformerEncoder.html">PyTorch TransformerEncoder</a>。正文API以当前仓库为准，不随外部网页变化。</p>""",
    )
    nav = "".join(f'<a href="#{k}">{escape(t)}</a>' for k, t, _ in sections)
    body = "".join(
        f'<section id="{k}"><h2>{escape(t)}</h2>{b}</section>' for k, t, b in sections
    )
    css = """*{box-sizing:border-box}[hidden]{display:none!important}html{scroll-behavior:smooth}body{margin:0;background:#f5f7fb;color:#172539;font:16px/1.75 system-ui,-apple-system,"Noto Sans CJK SC",sans-serif}aside{position:fixed;inset:0 auto 0 0;width:270px;overflow:auto;background:#102437;color:#d9e6ef;padding:26px 20px}aside h1{font-size:21px;line-height:1.4}aside p{font-size:12px;color:#aac0d0}aside a{display:block;color:#d3e1eb;text-decoration:none;padding:8px 0;font-size:13px;border-bottom:1px solid #254052}aside input{width:100%;padding:9px;border:1px solid #36566e;border-radius:6px;background:#1c3549;color:white}main{max-width:1300px;margin-left:270px;padding:34px 46px 80px}header{padding:10px 0 28px}header h1{font-size:34px;line-height:1.35;margin:8px 0}header p{color:#5d7083}section{background:white;border:1px solid #e1e8ef;border-radius:12px;padding:26px 30px;margin:0 0 24px;scroll-margin-top:20px}h2{font-size:24px;margin:0 0 18px;color:#104f70}p{margin:12px 0}.table-wrap{overflow:auto}table{width:100%;border-collapse:collapse;font-size:14px;margin:16px 0}td,th{border-bottom:1px solid #dde5ee;text-align:left;vertical-align:top;padding:11px 12px;overflow-wrap:anywhere}th{background:#edf4f8;color:#25445a}td:first-child{min-width:160px;font-weight:550}pre{background:#102437;color:#e3eff5;padding:19px;border-radius:8px;overflow:auto;font:13px/1.65 ui-monospace,monospace}code{white-space:pre}.notice{border-left:4px solid #d6a13c;background:#fff7e6;padding:14px 18px;margin:18px 0}.source{font:12px/1.6 ui-monospace,monospace;color:#627588;overflow-wrap:anywhere}img{max-width:100%;height:auto}a{color:#0a6989}button{border:0;background:#0b7192;color:white;border-radius:6px;padding:9px 16px;cursor:pointer}.tag{font-size:12px;background:#e0edf3;color:#17536e;padding:4px 9px;border-radius:5px}#empty{display:none}@media(max-width:900px){aside{position:static;width:auto;max-height:340px}main{margin:0;padding:20px}section{padding:20px}header h1{font-size:28px}}@media print{aside,button{display:none}main{margin:0;padding:0}body{background:white;font-size:11pt}section{border:0;padding:10px 0;break-before:auto}pre{white-space:pre-wrap;color:black;background:#f4f4f4}code{white-space:pre-wrap}tr,img{break-inside:avoid}}"""
    js = """const input=document.querySelector('#search');input.addEventListener('input',()=>{const q=input.value.toLowerCase().trim();let n=0;for(const s of document.querySelectorAll('main section')){s.hidden=q&&!s.textContent.toLowerCase().includes(q);if(!s.hidden)n++}for(const link of document.querySelectorAll('nav a')){link.hidden=document.getElementById(link.hash.slice(1)).hidden}document.querySelector('#empty').style.display=n?'none':'block'});document.querySelector('#print').addEventListener('click',()=>window.print());"""
    page = (
        '<!doctype html><html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><meta name="description" content="无人机预测器原理、接口、采样与实验离线参考"><title>无人机预测器 · 原理与API</title><style>'
        + css
        + '</style></head><body><aside><h1>无人机预测器<br>原理与 API</h1><p>离线单文件 · 2026-12-01<br>根据本地源码生成</p><input id="search" type="search" placeholder="搜索预测器 / API" aria-label="搜索文档"><nav>'
        + nav
        + '</nav></aside><main><header><span class="tag">UAV PREDICTION REFERENCE</span><h1>从运动假设到学习式动力学</h1><p>输入契约、模型原理、配置、API、ROS接入与实验边界。</p><button id="print">打印 / 保存为PDF</button></header><p id="empty">没有匹配内容。</p>'
        + body
        + "</main><script>"
        + js
        + "</script></body></html>"
    )
    destination.parent.mkdir(parents=True, exist_ok=True)
    destination.write_text(page)
    print(
        f"Wrote {destination} ({len(sections)} sections, {len(page.encode()):,} bytes)"
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--output", type=Path, default=ROOT / "assets/docs/predictors.html"
    )
    build(parser.parse_args().output)

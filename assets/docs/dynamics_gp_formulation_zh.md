# 刚体动力学与高斯过程残差预测

本文定义当前实现中的坐标系、离散传播、因果位姿拟合、六输出高斯过程和位置融合。动力学滤波从带噪位置和姿态估计当前状态，名义模型向前积分，高斯过程在各预测时距修正名义位姿。实验融合另用较短的角速度拟合改进近端位置。

## 1. 坐标、状态与动力学

记 $p,v\in\mathbb R^3$ 为世界系位置和速度，$R\in SO(3)$ 将机体系向量映射到世界系，$\omega\in\mathbb R^3$ 为右手系机体角速度。$e_3=(0,0,1)^\top$ 在各自坐标系表示第三轴，世界系重力为 $-ge_3$。定义叉乘矩阵 $[a]_\times b=a\times b$，$\operatorname{Exp}(a)=\exp([a]_\times)$，$\operatorname{Log}$ 输出主值旋转向量。实现通过 Sophus 调用指数和对数映射。

状态为 $x=(p,v,R,\omega,c,u)$。令 $c=T/m$，单位为 $\mathrm{m\,s^{-2}}$。惯量比已知时，$J$ 是正的对角惯量矩阵或其统一缩放，$u=J^{-1}\tau_b$ 表示惯量归一化力矩，单位为 $\mathrm{rad\,s^{-2}}$。若 $J$ 只给比例，$\tau_b$ 也须采用相同尺度。惯量未知时置陀螺耦合项为零，使 $u$ 成为等效机体角加速度。位姿观测无法直接给出绝对力矩。

$$
\begin{aligned}
\dot p &= v, &
\dot v &= cRe_3-ge_3, &
\dot R &= R[\omega]_\times,\\
\dot\omega &= u+C(\omega),&
C(\omega)&=
\begin{cases}
-J^{-1}(\omega\times J\omega),&\text{已知惯量比},\\
0,&\text{无惯量比}.
\end{cases}
\end{aligned}
$$

观测更新期间，$c,u$ 的名义导数为零，过程噪声将它们建模为随机游走。自由预测期间，改进配置使用 $\dot c=-(c-g)/\tau_c,\ \dot u=-u/\tau_u$。因此趋于零的是比推力相对悬停值的偏差和旋转输入。剩余机体角速度与姿态仍按刚体方程演化。横风、阻力等未显式建模的加速度可进入预测残差。 [动力学实现](../../src/predictor/src/dynamics_predictor.cpp) · [SO(3) 封装](../../src/predictor/src/rotation.cpp)

## 2. 位姿观测与右乘误差状态 EKF

定义误差 $\delta x=(\delta p,\delta v,\delta\theta,\delta\omega,\delta c,\delta u)$，各加性分量为真实值减估计值，姿态由 $R=\widehat R\operatorname{Exp}(\delta\theta)$ 定义。误差维度为 $3+3+3+3+1+3=16$。用第一帧位姿初始化 $(\widehat p,\widehat R)$，其他分量初始化为 $(\widehat v,\widehat\omega,\widehat c,\widehat u)=(0,0,g,0)$。初始协方差按相同分块顺序为 $\operatorname{diag}(\sigma_p^2 I_3,4I_3,\sigma_R^2 I_3,I_3,4,I_3)$。

连续一阶误差方程 $\delta\dot x=A\delta x+n$ 的非零候选块为

$$
\begin{aligned}
 A_{pv}&=I_3,&
 A_{v\theta}&=-\widehat c\,\widehat R[e_3]_\times,&
 A_{vc}&=\widehat R e_3,\\
 A_{\theta\theta}&=-[\widehat\omega]_\times,&
 A_{\theta\omega}&=I_3,& A_{\omega u}&=I_3,\\
 A_{\omega\omega}&=J^{-1}([J\widehat\omega]_\times-[\widehat\omega]_\times J).
\end{aligned}
$$

无惯量比时 $A_{\omega\omega}=0$。其中 $[\delta\theta]_\times e_3=-[e_3]_\times\delta\theta$ 给出平动姿态块的负号。对 $R=\widehat R\operatorname{Exp}(\delta\theta)$ 求导并保留一阶项，得到 $\delta\dot\theta=-[\widehat\omega]_\times\delta\theta+\delta\omega$。对 $\omega\times J\omega$ 求变分，得到 $-[J\omega]_\times\delta\omega+[\omega]_\times J\delta\omega$。

设积分子步为 $h$。每个子步在线性化点推进协方差后，再积分名义状态。实现使用二阶转移近似与中点噪声离散化

$$
\begin{aligned}
 F_h&=I_{16}+hA+\tfrac12h^2 A^2,&
 M_h&=I_{16}+\tfrac12 h A,\\
 D&=\operatorname{diag}(0_3,0.0025 I_3,0_3,0.0025 I_3,\sigma_c^2,\sigma_u^2 I_3),&
 P^-&=F_h P F_h^\top+hM_h D M_h^\top .
\end{aligned}
$$

这里 $0_3$ 表示 $3\times3$ 零块，默认 $(\sigma_c,\sigma_u)=(0.5,0.15)$。设本帧观测为 $(p^o,R^o)$，测量模型为 $p^o=p+\epsilon_p,\ R^o=R\operatorname{Exp}(\epsilon_R)$。在零误差和零噪声处线性化，得到 $H\delta x=(\delta p,\delta\theta)$。$N=\operatorname{diag}(\sigma_p^2 I_3,\sigma_R^2 I_3)$ 是 $(\epsilon_p,\epsilon_R)$ 的协方差，默认 $(\sigma_p,\sigma_R)=(0.15\,\mathrm m,0.05\,\mathrm{rad})$。观测更新为

$$
\begin{aligned}
 r&=\begin{bmatrix}p^o-\widehat p^-\\ \operatorname{Log}((\widehat R^-)^\top R^o)\end{bmatrix},&
 K&=P^-H^\top(HP^-H^\top+N)^{-1},&
 d&=Kr,\\
 \widehat R^+&=\widehat R^-\operatorname{Exp}(d_\theta),&
 \widehat c^+&=\operatorname{clip}_{[0,3g]}(\widehat c^-+d_c),\\
 P_J&=(I_{16}-KH)P^-(I_{16}-KH)^\top+KNK^\top,&
 P^+&=\operatorname{sym}(G P_J G^\top).
\end{aligned}
$$

位置、速度、角速度和旋转输入直接加上对应 $d$。代码通过 LDLT 求解增益所需的线性方程。重置矩阵 $G$ 除姿态块 $I_3-\frac12[d_\theta]_\times$ 外为单位阵，源于 $\operatorname{Log}(\operatorname{Exp}(-d_\theta)\operatorname{Exp}(d_\theta+\epsilon))=J_r(d_\theta)\epsilon+O(\|\epsilon\|^2)$ 后再对 $d_\theta$ 作一阶近似。$\operatorname{sym}(P)=(P+P^\top)/2$。此处的 Joseph 更新和重置对应局部线性化，推力截断没有单独重算协方差。 [EKF 实现及默认参数](../../src/predictor/src/dynamics_predictor.cpp) · [SO(3) 雅可比与误差状态参考](https://arxiv.org/abs/1812.01537)

## 3. 因果差分与预测起点

设预测原点为 $t_0$，最近一次观测为 $(p_0^o,R_0^o)$。在过去 $T_w$ 秒内，用 $s_i=(t_i-t_0)/T_w$ 归一化时间，将姿态投影到最新观测的旋转图中。给定 $n$ 个样本，令

$$
 y_i=\begin{bmatrix}p_i^o-p_0^o\\
 \operatorname{Log}((R_0^o)^\top R_i^o)\end{bmatrix},
 \qquad
 q(s)=b_0+s b_1+\tfrac12s^2 b_2+\tfrac16s^3 b_3,
 \qquad
 \min_{b_0,\ldots,b_3}
 \sum_i\|q(s_i)-y_i\|^2+n\lambda\|b_3\|^2 .
$$

代码以带列主元的 QR 求解六列共用的设计矩阵，读取窗口右端一阶导数 $b_1/T_w$ 和二阶导数 $b_2/T_w^2$。三阶惩罚作用在归一化时间坐标上。向前追溯时遇到对数向量模长 $\ge 2.8$ rad 就截断。改进动力学还要求样本数至少为 4、有效跨度至少为 $0.6T_w$、设计矩阵满列秩且二阶导数有限。

分记右端的平动二阶导数为 $\ddot p_f$，旋转向量的拟合值及导数为 $\phi_f,\dot\phi_f,\ddot\phi_f$。改进动力学的起点修正严格按实现写为

$$
\begin{aligned}
 c_f &= \operatorname{clip}_{[0,3g]}\!\left[
   (\widehat R e_3)^\top(\ddot p_f+ge_3)\right],\\
 u_f &= \widehat R^\top R_0^o\,\ddot\phi_f-C(\widehat\omega),\\
 c_0 &= (1-\rho_c)\widehat c+\rho_c c_f,\qquad
 u_0 = (1-\rho_u)\widehat u+\rho_u u_f .
\end{aligned}
$$

此修正作用于预测起点的状态副本。当前改进配置为 $T_w=1.25\,\mathrm s,\ \lambda=10^{-4},\ (\rho_c,\rho_u)=(0,1)$，因此比推力沿用 EKF，旋转输入接受转换到估计机体系的二阶差分。生产修正保留 EKF 速度和角速度。拟合与滤波共享观测，因而这里不做第二次独立观测的协方差更新。

对于局部拟合曲线 $R_f(t)=R_0^o\operatorname{Exp}(\phi(t))$，角速度和角加速度的精确微分关系为

$$
\begin{aligned}
 J_r(\phi)&=I_3-\frac{1-\cos a}{a^2}[\phi]_\times
             +\frac{a-\sin a}{a^3}[\phi]_\times^2,\quad a=\|\phi\|,\qquad
 J_l(\phi)=J_r(-\phi),\\
 \omega_{b,f}&=J_r(\phi)\dot\phi,\qquad
 \dot\omega_{b,f}=J_r(\phi)\ddot\phi+
       \big(DJ_r(\phi)[\dot\phi]\big)\dot\phi,\\
 \omega_{w,f}&=R_0^o J_l(\phi)\dot\phi .
\end{aligned}
$$

$J_{r/l}$ 在原点取连续极限 $I_3$，小角度展开为 $I_3\mp\tfrac12[\phi]_\times+\tfrac16[\phi]_\times^2$。生产公式中的 $u_f$ 将角加速度按局部小角度近似换到估计机体系，省略了旋转雅可比及其导数对二阶项的修正。窗口右端是估计时刻，因果拟合仍可能在大机动中表现出滞后或过度平滑。

实验的**短窗分支**另外使用一段 $0.85\,\mathrm s$ 的过去位姿和相同 $\lambda$，用下式替换预测起点角速度，再积分相同的改进动力学

$$
 \omega_0^{\rm short}=\widehat R^\top R_0^o J_l(\phi_f)\dot\phi_f.
$$

短窗分支按自身窗口计算一阶导数。起点位置、姿态、速度、比推力与旋转输入估计保持同一改进动力学值，角速度替换发生在它们计算之后。本文实验未给定惯量比，在一般带耦合模型里更换角速度还会改变传播时计算的 $C(\omega)$。 [改进配置](../../src/predictor/config/dynamics_refined.yaml) · [短窗实验实现](../../outputs/dynamics_diagnostics_gp_20261206.w6XEoZ/reproduce/pilot_rate.cpp)

## 4. 指数衰减与名义积分

每段时长 $\Delta$ 以 $h=\Delta/\max(1,\lceil\Delta/h_{\max}\rceil)$ 积分，$h_{\max}=0.02\,\mathrm s$。令 $r_c=\exp(-h/(2\tau_c)),\ r_u=\exp(-h/(2\tau_u))$。改进配置取 $\tau_c=0.12\,\mathrm s,\ \tau_u=0.06\,\mathrm s$。每个子步依次使用

$$
\begin{aligned}
 \alpha_0&=u+C(\omega),&
 \omega_m&=\omega+\tfrac12h\alpha_0,\\
 R_m&=R\operatorname{Exp}(\tfrac12h\omega+\tfrac18h^2\alpha_0),&
 c_m&=g+(c-g)r_c,&u_m&=u r_u,\\
 a_m&=c_m R_m e_3-ge_3,\\
 p^+&=p+hv+\tfrac12h^2a_m,&v^+&=v+ha_m,\\
 R^+&=R\operatorname{Exp}(h\omega_m),&
 \omega^+&=\omega+h(u_m+C(\omega_m)),\\
 c^+&=g+(c-g)r_c^2,&u^+&=u r_u^2.
\end{aligned}
$$

输入衰减按解析解取半步和整步值，姿态和速度采用中点近似，位置用中点加速度作本子步的常加速度积分。观测间传播取 $r_c=r_u=1$。自由预测禁用某项衰减时，对应因子也取 1。原版动力学自由预测保持 $c$，默认在初始步把 $u$ 置零，可配置保持 $u$。预测间隔为 $0.1\,\mathrm s$ 的整数倍，输出各完整预测步长的终点。 [传播代码](../../src/predictor/src/dynamics_predictor.cpp)

## 5. 六输出高斯过程

给定一段观测历史，参考动力学重新处理该窗口，以当前滤波位姿 $(\widehat p_0,\widehat R_0)$ 为特征基准。对时距 $t>0$，用传播得到的 $(p_D,R_D,v_D,\omega_D)$ 和同期真值 $(p^\star,R^\star)$ 构造

$$
 x(t)=
 \begin{bmatrix}
 p_D(t)-\widehat p_0\\
 \operatorname{Log}(\widehat R_0^\top R_D(t))\\
 v_D(t)\\ \omega_D(t)\\ t
 \end{bmatrix}\in\mathbb R^{13},\qquad
 y(t)=
 \begin{bmatrix}
 p^\star(t)-p_D(t)\\
 \operatorname{Log}(R_D(t)^\top R^\star(t))
 \end{bmatrix}\in\mathbb R^6 .
$$

位置残差在世界系，姿态残差取名义旋转的右乘切空间，$\omega_D$ 为机体系角速度。所有查询特征来自截至 $t_0$ 的观测和名义外推。真值仅供训练标签或离线评分。

用训练行的逐列总体标准差 $s_x$ 做标准化，即 $z=(x-\mu_x)\oslash\max(s_x,10^{-3})$。记 $Y_c$ 的各行为 $y_i^\top-\mu_y^\top$，$S=Y_c^\top Y_c/n$。模型使用固定输出协方差 $B=0.9S+0.1\operatorname{diag}(\max(\operatorname{diag} S,10^{-8}))$。多输出核与训练噪声为

$$
 k(z,z')=\exp[-\|z-z'\|^2/(2\ell^2)],\qquad
 \operatorname{Cov}(f(z),f(z'))=k(z,z')B,\qquad
 y_i=\mu_y+f(z_i)+\epsilon_i,\quad
 \epsilon_i\overset{\mathrm{iid}}{\sim}\mathcal N(0,\eta B).
$$

$\ell$ 是标准化空间中共享的长度尺度，$\eta$ 是无量纲噪声方差乘子。用 $K_{ij}=k(z_i,z_j)$，$\varepsilon=10^{-8}$，$A_K=K+(\eta+\varepsilon)I_n$。按样本堆叠各六维残差，训练块为 $A_K\otimes B$，查询与训练的交叉块为 $k_z^\top\otimes B$。乘以训练块的逆得到 $(k_z^\top A_K^{-1})\otimes I_6$，因此所有输出共用同一 Cholesky 分解

$$
 LL^\top=K+(\eta+\varepsilon)I_n,\qquad
 W=L^{-\top}L^{-1}Y_c,\qquad
 m(z)=\mu_y+W^\top k_z,\quad [k_z]_i=k(z_i,z).
$$

$\varepsilon$ 用于数值稳定。将条件均值拆成 $(m_p,m_\theta)$，用

$$
 p_G=p_D+m_p,\qquad R_G=R_D\operatorname{Exp}(m_\theta)
$$

得到输出位姿。GP 在名义传播完成后修正各未来点，后一个名义积分步骤继续沿用名义状态。

对于同一条预测中的查询点 $i,j$，令 $a_i=L^{-1}k_{z_i}$。潜函数方差因子为 $k(z_i,z_j)-a_i^\top a_j$。C++ 输出含噪位姿的联合协方差，标量因子和切空间变换为

$$
\begin{aligned}
 s_{ij}&=
 \begin{cases}
 \max(0,1-a_i^\top a_i)+\eta,&i=j,\\
 k(z_i,z_j)-a_i^\top a_j,&i\ne j,
 \end{cases}\\
 T_i&=\operatorname{diag}(I_3,J_r(m_{\theta,i})),\qquad
 P^G_{ij}=s_{ij}T_i B T_j^\top .
\end{aligned}
$$

$P^G_{ij}$ 是位置与预测均值姿态右切空间中的 $6\times6$ 块。切空间重定位是一阶近似。该协方差以名义特征为条件，未显式传播 EKF 状态或名义特征的不确定性，也未做覆盖率校准。 [C++ GP 实现](../../src/predictor/src/gaussian_predictor.cpp) · [GP 条件分布与 Cholesky 参考](https://gaussianprocess.org/gpml/chapters/RW2.pdf)

本轮沿用上一轮独立训练、验证导出的权重。每种 GP 选取 960 条训练行，即 8 类轨迹 $\times$ 2 档机动 $\times$ 20 个时距 $\times$ 3 行。验证按 $0.15\,\mathrm{FDE}_{0.5}+0.25\,\mathrm{FDE}_{1.0}+0.60\,\mathrm{FDE}_{2.0}$ 选核参数。纯 GPR 以最后一帧位姿为参考，特征由整段历史首尾位移、相对转角、近期约 0.5 秒的位移差分和旋转差分，以及时距构成。

| 回归模型 | 名义参考 | $\ell$ | $\eta$ |
| --- | --- | ---: | ---: |
| 纯 GPR | 最新观测位姿 | 2.5 | 0.30 |
| 原动力学 + GP | 原版动力学 | 8.0 | 0.03 |
| 改进动力学 + GP | 因果差分与衰减动力学 | 8.0 | 0.03 |

[选参和训练脚本](../../outputs/dynamics_diagnostics_gp_20261206.w6XEoZ/reproduce/gp_experiment.py) · [权重来源](../../outputs/dynamics_diagnostics_gp_20261206.w6XEoZ/reproduce/provenance.json)

## 6. 短窗动力学与 GP 的位置融合

对同一观测原点，分别得到短窗角速度版的位置 $p_S$ 与改进动力学 + GP 的位置 $p_G$。后者仍使用训练时的名义参考，不替换名义角速度。融合两条绝对位置预测

$$
 s(t)=\operatorname{clip}_{[0,1]}\!\left(\frac{t-0.5}{1.0-0.5}\right),\qquad
 w(t)=3s(t)^2-2s(t)^3,\qquad
 p_F(t)=(1-w(t))p_S(t)+w(t)p_G(t).
$$

$t\le0.5\,\mathrm s$ 时完全使用短窗位置，$t\ge1.0\,\mathrm s$ 时完全使用改进动力学 + GP 的位置。过渡权重在两端的一阶导数都为零，因此在分支采用可微连续插值时，融合位置与两端分支的一阶导数接合。实验输出是离散位置点。两分支共享观测，融合协方差需要交叉项 $w(1-w)(P_{SG}+P_{GS})$，本实验未估计该项，也未融合姿态。生产接口可直接使用动力学 + GP。这一位置融合由离线实验脚本执行。 [双分支实验代码](../../outputs/dynamics_diagnostics_gp_20261206.w6XEoZ/reproduce/two_stage.py)

## 7. 位置指标

对预测原点和噪声实例组成的窗口 $j$，$e_{jk}=\|p_{jk}-p^\star_{jk}\|_2$。到第 $k$ 个时刻，窗口 FDE 为 $e_{jk}$，窗口 ADE 为 $k^{-1}\sum_{q=1}^k e_{jq}$。先对同一飞行内的窗口求均值，再按飞行等权汇总。两模型差值在同一飞行上配对，置信区间按轨迹族内的独立飞行单元重采样，保留每种噪声和每个窗口的组内关联。

/// @file
/// @brief 刚体状态与动力学预测器接口。

#pragma once

#include <deque>

#include "core/diagnostics.hpp"
#include "core/predictor.hpp"

namespace predictor
{
  /// @brief 仅用位姿观测估计运动所需的噪声、积分和刚体参数。
  struct DynamicsSettings
  {
    static constexpr double default_intent_window = 1.5;
    double gravity = 9.81;  ///< 重力加速度大小，单位为米每二次方秒。
    double position_std = .15;  ///< 位置测量噪声标准差，单位为米。
    double attitude_std = .05;  ///< 局部姿态测量噪声标准差，单位为弧度。
    double thrust_diffusion = .5;  ///< 单位质量推力的过程噪声扩散系数。
    double angular_input_diffusion = .15;  ///< 旋转输入的过程噪声扩散系数。
    double warmup = .5;  ///< 开始预测前所需的最短观测时长，单位为秒。
    double integration_step = .02;  ///< 内部积分子步的最大步长，单位为秒。
    std::optional<Eigen::Vector3d> inertia_ratio;  ///< 沿机体三个主轴的相对转动惯量。
    bool hold_rotational_input = false;  ///< 是否在预测期间保持估计出的旋转输入。
    double derivative_window = 0.;  ///< 因果位姿拟合窗口（秒），零表示关闭。
    double thrust_derivative_weight = .25;  ///< 拟合比推力相对于 EKF 比推力的混合比例。
    double rotational_derivative_weight = .25;  ///< 拟合旋转输入相对于 EKF 输入的混合比例。
    double derivative_jerk_penalty = .001;  ///< 无量纲时间轴上的三阶项正则权重。
    double thrust_decay_time = 0.;  ///< 比推力偏差衰减到悬停值的时间常数（秒）。
    double rotational_input_decay_time = 0.;  ///< 旋转输入衰减到零的时间常数（秒）。
    double intent_window = 0.;  ///< 拟合机动趋势的历史窗口（秒），零表示关闭。
    bool intent_restoring_trend = true;  ///< 消融实验可关闭恢复趋势，保留推力向量传播。
  };

  /// @brief 某一时刻估计或向前积分得到的刚体状态。
  struct DynamicsState
  {
    Eigen::Vector3d position = Eigen::Vector3d::Zero();  ///< 世界坐标系下的位置，单位为米。
    Eigen::Vector3d velocity = Eigen::Vector3d::Zero();  ///< 世界坐标系下的速度，单位为米每秒。
    Eigen::Matrix3d rotation = Eigen::Matrix3d::Identity();  ///< 将机体系向量转换到世界坐标系的旋转矩阵。
    Eigen::Vector3d body_rate = Eigen::Vector3d::Zero();  ///< 机体系角速度，单位为弧度每秒。
    double specific_thrust = 0.0;  ///< 沿机体 +Z 轴的单位质量推力，单位为米每二次方秒。
    /// 已知惯量比时为逆惯量矩阵乘力矩，否则为等效角加速度。
    Eigen::Vector3d rotational_input = Eigen::Vector3d::Zero();
    double restoring_rate_squared = 0.;  ///< 推进当前预测所用的恢复系数 k，单位 s⁻²。
  };

  /**
   * @brief 用 Sophus 的指数映射将旋转向量转换为 SO(3) 旋转矩阵。
   * @param[in] rotation_vector 单位旋转轴乘以旋转角，角度用弧度表示。
   * @return 相应的旋转矩阵。输入为零向量时返回单位矩阵。
   */
  Eigen::Matrix3d rotationExp(const Eigen::Vector3d &rotation_vector);

  /**
   * @brief 用 Sophus 的对数映射将旋转矩阵转换为主值旋转向量。
   * @param[in] rotation SO(3) 上的旋转矩阵。
   * @return 单位旋转轴乘以主值旋转角，角度用弧度表示。
   */
  Eigen::Vector3d rotationLog(const Eigen::Matrix3d &rotation);

  /// @brief 用误差状态卡尔曼滤波从位姿观测中估计刚体运动。
  class DynamicsPredictor final : public Predictor, public DiagnosticsProvider
  {
   public:
    /**
     * @param[in] settings 噪声系数、积分限制和可选的惯量比。
     * @throws std::invalid_argument 动力学参数无效时抛出。
     */
    explicit DynamicsPredictor(DynamicsSettings settings = {});
    void update(const Observation &observation) override;
    bool ready() const override;
    void reset() override;
    PositionTrajectory predict(double step, int count) const override;
    /**
     * @brief 从当前估计出发向前积分，得到包含姿态和隐含输入的完整状态。
     * @param[in] step 相邻返回状态的时间间隔，单位为秒。
     * @param[in] count 要输出的未来状态数。
     * @return 最近一次观测之后第 step 秒到第 count * step 秒的状态。
     * @throws std::invalid_argument 步长或点数非法，或总预测时长超过 60 秒时抛出。
     * @throws std::logic_error 历史观测时长不足时抛出。
     */
    std::vector<DynamicsState> predictStates(double step, int count) const;

    /**
     * @return 最近一次观测时刻的状态估计副本。启用局部拟合时，输入含拟合修正。
     * @throws std::logic_error 尚未接收到任何观测时抛出。
     */
    DynamicsState state() const;
    Diagnostics diagnostics() const override;

   private:
    using Covariance = Eigen::Matrix<double, 16, 16>;
    struct PoseSample
    {
      double timestamp;
      Eigen::Vector3d position;
      Eigen::Matrix3d rotation;
    };

    void advance(DynamicsState &state, double dt, double thrust_retention = 1.,
                 double rotation_retention = 1.) const;
    Eigen::Vector3d coupling(const Eigen::Vector3d &rate) const;
    void propagateCovariance(double dt);
    void rememberPose(const Observation &observation, const Eigen::Matrix3d &rotation);
    void refineInputs(DynamicsState &state) const;
    std::vector<DynamicsState> predictIntentStates(const DynamicsState &origin, double step, int count) const;

    DynamicsSettings settings_;
    DynamicsState state_;
    Covariance covariance_;
    std::deque<PoseSample> poses_;
    std::optional<double> first_time_;
    double last_time_ = 0.0;
  };
}

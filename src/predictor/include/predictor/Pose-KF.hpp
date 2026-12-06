/// @file
/// @brief Pose-KF 的配置和公开接口。

#pragma once

#include <Eigen/Dense>
#include "core/diagnostics.hpp"
#include "core/predictor.hpp"

namespace predictor
{
  /// @brief 六维 Pose-KF 使用的噪声与重力参数。
  struct PoseKFSettings
  {
    double process_variance     = 0.01;  ///< 论文中的过程噪声方差 sigma_q。
    double measurement_variance = 0.1;   ///< 位置测量噪声方差 sigma_r，单位为平方米。
    double gravity              = 9.81;  ///< 重力加速度大小，单位为米每二次方秒。
    double world_up_sign        = 1.0;   ///< ROS 东北天坐标系取 +1，世界 Z 轴向下为正时取 -1。
  };

  /**
   * @brief 以世界坐标系位置和速度为六维状态的卡尔曼滤波器。
   * @details 用观测姿态推进状态，再用观测位置修正状态估计。
   *          预测期间将最近一次观测姿态保持固定。
   */
  class PoseKF final : public Predictor, public DiagnosticsProvider
  {
   public:
    /**
     * @param[in] settings 噪声方差、重力加速度以及世界 Z 轴的符号约定。
     * @throws std::invalid_argument 方差、重力大小或世界 Z 轴符号不合法时抛出。
     */
    explicit PoseKF(PoseKFSettings settings = {});
    void               update(const Observation &observation) override;
    PositionTrajectory predict(double step, int count) const override;
    void               reset() override;
    Diagnostics        diagnostics() const override;

   private:
    using State      = Eigen::Matrix<double, 6, 1>;
    using Covariance = Eigen::Matrix<double, 6, 6>;
    void                  propagate(State &state, Covariance &covariance, double dt,
                                    const Eigen::Quaterniond &orientation) const;
    PoseKFSettings        settings_;
    std::optional<double> timestamp_;
    State                 state_       = State::Zero();
    Covariance            covariance_  = Covariance::Identity();
    Eigen::Quaterniond    orientation_ = Eigen::Quaterniond::Identity();
    mutable std::optional<Eigen::Matrix3d> forecast_covariance_;
  };
}  // namespace predictor

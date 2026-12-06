/// @file
/// @brief 供仿真和可视化使用的可选诊断接口。

#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <limits>
#include <optional>
#include <string>
#include <vector>

namespace predictor
{
  /**
   * @brief 仿真和可视化可用的状态估计与不确定性。
   * @details 向量或协方差矩阵中无法提供的分量用 NaN 表示。
   *          姿态或整块协方差矩阵不可用时，对应的可选值为空。
   */
  struct Diagnostics
  {
    static constexpr double           unavailable      = std::numeric_limits<double>::quiet_NaN();
    /// 世界坐标系下的位置，单位为米。
    Eigen::Vector3d                   position         = Eigen::Vector3d::Constant(unavailable);
    /// 世界坐标系下的速度，单位为米每秒。
    Eigen::Vector3d                   velocity         = Eigen::Vector3d::Constant(unavailable);
    /// 机体系角速度，单位为弧度每秒。
    Eigen::Vector3d                   angular_velocity = Eigen::Vector3d::Constant(unavailable);
    std::optional<Eigen::Quaterniond> orientation;  ///< 从机体坐标系到世界坐标系的旋转。
    std::optional<Eigen::Matrix<double, 6, 6>> pose_covariance;  ///< 前三维对应世界位置，后三维对应绕世界坐标轴的旋转。
    std::optional<Eigen::Matrix<double, 6, 6>> twist_covariance;  ///< 前三维对应线速度，后三维对应角速度。
    /// 最近一次预测终点的世界坐标系位置协方差。
    std::optional<Eigen::Matrix3d> forecast_endpoint_covariance;
  };

  /// @brief 为支持诊断的预测器提供位置预测之外的可选接口。
  class DiagnosticsProvider
  {
   public:
    virtual ~DiagnosticsProvider()          = default;
    /// @return 当前状态估计和最近一次预测所能提供的诊断量。
    virtual Diagnostics diagnostics() const = 0;
  };
}  // namespace predictor

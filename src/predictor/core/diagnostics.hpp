/// @file
/// @brief Optional diagnostic interface for simulation and visualization.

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
   * @brief Optional estimate and uncertainty for simulation and visualization.
   * @details NaN marks unavailable vector components and covariance entries. A missing optional
   *          denotes an unavailable orientation or covariance matrix.
   */
  struct Diagnostics
  {
    static constexpr double           unavailable      = std::numeric_limits<double>::quiet_NaN();
    /// World position in metres.
    Eigen::Vector3d                   position         = Eigen::Vector3d::Constant(unavailable);
    /// World velocity in m/s.
    Eigen::Vector3d                   velocity         = Eigen::Vector3d::Constant(unavailable);
    /// Body rate in rad/s.
    Eigen::Vector3d                   angular_velocity = Eigen::Vector3d::Constant(unavailable);
    std::optional<Eigen::Quaterniond> orientation;  ///< Rotation from body frame to world frame.
    std::optional<Eigen::Matrix<double, 6, 6>> pose_covariance;  ///< XYZ, then world rotation axes.
    std::optional<Eigen::Matrix<double, 6, 6>> twist_covariance;  ///< Linear XYZ, then angular XYZ.
    /// World XYZ covariance at the latest forecast endpoint.
    std::optional<Eigen::Matrix3d> forecast_endpoint_covariance;
  };

  /// @brief Optional extension for predictors that expose diagnostics alongside position forecasts.
  class DiagnosticsProvider
  {
   public:
    virtual ~DiagnosticsProvider()          = default;
    /// @return Diagnostics available from the current estimate and latest forecast.
    virtual Diagnostics diagnostics() const = 0;
  };
}  // namespace predictor

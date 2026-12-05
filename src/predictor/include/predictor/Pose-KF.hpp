/// @file
/// @brief Pose-KF settings and public interface.

#pragma once

#include <Eigen/Dense>
#include "core/diagnostics.hpp"
#include "core/predictor.hpp"

namespace predictor
{
  /// @brief Noise and gravity parameters for the six-state Pose-KF.
  struct PoseKFSettings
  {
    double process_variance     = 0.01;  ///< Process variance sigma_q from the paper.
    double measurement_variance = 0.1;   ///< Position measurement variance sigma_r in m².
    double gravity              = 9.81;  ///< Gravity magnitude in m/s².
    double world_up_sign        = 1.0;   ///< +1 for ROS ENU, -1 for a down-positive world Z axis.
  };

  /**
   * @brief Kalman filter with world position and velocity as its six state components.
   * @details Observed attitude drives propagation and observed position corrects the estimate.
   *          Forecasts hold the latest attitude fixed.
   */
  class PoseKF final : public Predictor, public DiagnosticsProvider
  {
   public:
    /**
     * @param[in] settings Noise variances, gravity and world Z convention.
     * @throws std::invalid_argument If a variance, gravity or the world Z sign is invalid.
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

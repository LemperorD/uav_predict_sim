/// @file
/// @brief Rigid-body state and dynamics predictor interface.

#pragma once

#include "core/diagnostics.hpp"
#include "core/predictor.hpp"

namespace predictor
{
  /// @brief Noise, integration and rigid-body model parameters for pose-only estimation.
  struct DynamicsSettings
  {
    double gravity = 9.81;  ///< Gravity magnitude in m/s².
    double position_std = .15;  ///< Position measurement standard deviation in metres.
    double attitude_std = .05;  ///< Local attitude measurement standard deviation in radians.
    double thrust_diffusion = .5;  ///< Process diffusion scale for specific thrust.
    double angular_input_diffusion = .15;  ///< Process diffusion scale for rotational input.
    double warmup = .5;  ///< Minimum observation span in seconds before forecasting.
    double integration_step = .02;  ///< Maximum internal integration step in seconds.
    std::optional<Eigen::Vector3d> inertia_ratio;  ///< Relative principal moments along body XYZ.
    bool hold_rotational_input = false;  ///< Hold the estimated rotational input during prediction.
  };

  /// @brief Estimated or propagated rigid-body state at one instant.
  struct DynamicsState
  {
    Eigen::Vector3d position = Eigen::Vector3d::Zero();  ///< World XYZ in metres.
    Eigen::Vector3d velocity = Eigen::Vector3d::Zero();  ///< World velocity in m/s.
    Eigen::Matrix3d rotation = Eigen::Matrix3d::Identity();  ///< Rotation from body to world.
    Eigen::Vector3d body_rate = Eigen::Vector3d::Zero();  ///< Body-axis angular velocity in rad/s.
    double specific_thrust = 0.0;  ///< Thrust per unit mass along body +Z in m/s².
    /// J^-1 times torque with an inertia ratio, effective angular acceleration otherwise.
    Eigen::Vector3d rotational_input = Eigen::Vector3d::Zero();
  };

  /**
   * @brief Convert an axis-angle vector to a rotation matrix on SO(3).
   * @param[in] rotation_vector Rotation axis scaled by its angle in radians.
   * @return Rotation matrix, with identity for the zero vector.
   */
  Eigen::Matrix3d rotationExp(const Eigen::Vector3d &rotation_vector);

  /**
   * @brief Convert a rotation matrix to its principal rotation vector.
   * @param[in] rotation Rotation matrix on SO(3).
   * @return Rotation axis scaled by the principal angle in radians.
   */
  Eigen::Vector3d rotationLog(const Eigen::Matrix3d &rotation);

  /// @brief Estimate rigid-body motion from observed poses with an error-state Kalman filter.
  class DynamicsPredictor final : public Predictor, public DiagnosticsProvider
  {
   public:
    /**
     * @param[in] settings Noise scales, integration limits and optional inertia ratios.
     * @throws std::invalid_argument If the dynamics parameters are invalid.
     */
    explicit DynamicsPredictor(DynamicsSettings settings = {});
    void update(const Observation &observation) override;
    bool ready() const override;
    void reset() override;
    PositionTrajectory predict(double step, int count) const override;
    /**
     * @brief Roll out a copy of the current estimate, including attitude and latent inputs.
     * @param[in] step Interval in seconds between returned states.
     * @param[in] count Number of future states to return.
     * @return States at step through count * step seconds after the latest observation.
     * @throws std::invalid_argument If the horizon is invalid or exceeds 60 seconds.
     * @throws std::logic_error If the observation window is still warming up.
     */
    std::vector<DynamicsState> predictStates(double step, int count) const;

    /**
     * @return A copy of the estimate at the latest observation timestamp.
     * @throws std::logic_error If no observation has been received.
     */
    DynamicsState state() const;
    Diagnostics diagnostics() const override;

   private:
    using Covariance = Eigen::Matrix<double, 16, 16>;
    void advance(DynamicsState &state, double dt) const;
    Eigen::Vector3d coupling(const Eigen::Vector3d &rate) const;
    void propagateCovariance(double dt);

    DynamicsSettings settings_;
    DynamicsState state_;
    Covariance covariance_;
    std::optional<double> first_time_;
    double last_time_ = 0.0;
  };
}

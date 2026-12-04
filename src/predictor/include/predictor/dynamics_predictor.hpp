#pragma once

#include "core/diagnostics.hpp"
#include "core/predictor.hpp"

namespace predictor
{
  struct DynamicsSettings
  {
    double gravity = 9.81;
    double position_std = .15;
    double attitude_std = .05;
    double thrust_diffusion = .5;
    double angular_input_diffusion = .15;
    double warmup = .5;
    double integration_step = .02;
    std::optional<Eigen::Vector3d> inertia_ratio;
    bool hold_rotational_input = false;
  };

  struct DynamicsState
  {
    Eigen::Vector3d position = Eigen::Vector3d::Zero();
    Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
    Eigen::Matrix3d rotation = Eigen::Matrix3d::Identity();
    Eigen::Vector3d body_rate = Eigen::Vector3d::Zero();
    double specific_thrust = 0.0;
    // J^-1 torque with a supplied inertia ratio, effective angular acceleration otherwise.
    Eigen::Vector3d rotational_input = Eigen::Vector3d::Zero();
  };

  Eigen::Matrix3d rotationExp(const Eigen::Vector3d &rotation_vector);
  Eigen::Vector3d rotationLog(const Eigen::Matrix3d &rotation);

  class DynamicsPredictor final : public Predictor, public DiagnosticsProvider
  {
   public:
    explicit DynamicsPredictor(DynamicsSettings settings = {});
    void update(const Observation &observation) override;
    bool ready() const override;
    void reset() override;
    PositionTrajectory predict(double step, int count) const override;
    std::vector<DynamicsState> predictStates(double step, int count) const;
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

/// @file
/// @brief 用历史位姿拟合水平机动趋势，并反解未来刚体输入。

#include "predictor/dynamics_predictor.hpp"

#include <algorithm>

namespace predictor
{
  namespace
  {
    constexpr double vertical_decay = 1. / .6;
    constexpr double initial_slope_decay = 1. / .22;
    constexpr double yaw_input_decay = 1. / .2;
    const Eigen::Vector3d up = Eigen::Vector3d::UnitZ();

    struct ForceSample
    {
      Eigen::Vector3d force, slope, curvature;
    };

    // 水平参考满足阻尼谐振形式。短暂补偿项使出发时刻的推力方向导数与估计角速度一致。
    ForceSample sampleForce(double t, double stiffness, const Eigen::Vector3d &initial_force,
                            const Eigen::Vector2d &velocity, const Eigen::Vector2d &initial_slope,
                            double gravity)
    {
      const double frequency = std::sqrt(stiffness);
      const double damping = .4 / (1. + 8. * stiffness);
      const double phase = frequency * t;
      const double harmonic_decay = std::exp(-damping * t);
      const Eigen::Vector2d horizontal = initial_force.head<2>();
      const Eigen::Vector2d harmonic = std::cos(phase) * horizontal - frequency * std::sin(phase) * velocity;
      const Eigen::Vector2d harmonic_slope = -frequency * std::sin(phase) * horizontal -
                                             stiffness * std::cos(phase) * velocity;
      const Eigen::Vector2d correction = initial_slope + stiffness * velocity + damping * horizontal;
      const double correction_decay = std::exp(-initial_slope_decay * t);
      const double vertical_offset = (initial_force.z() - gravity) * std::exp(-vertical_decay * t);
      ForceSample sample;
      sample.force << harmonic_decay * harmonic + t * correction_decay * correction,
                      gravity + vertical_offset;
      sample.slope << harmonic_decay * (harmonic_slope - damping * harmonic) +
                        (1. - initial_slope_decay * t) * correction_decay * correction,
                      -vertical_decay * vertical_offset;
      sample.curvature << harmonic_decay * ((damping * damping - stiffness) * harmonic -
                                             2. * damping * harmonic_slope) +
                            initial_slope_decay * (initial_slope_decay * t - 2.) * correction_decay * correction,
                          vertical_decay * vertical_decay * vertical_offset;
      return sample;
    }
  }

  std::vector<DynamicsState> DynamicsPredictor::predictIntentStates(const DynamicsState &origin, double step,
                                                                  int count) const
  {
    // 大倾角时用重力近似竖直比推力的误差过大，历史不足时也沿用常规传播。
    const Eigen::Vector3d initial_force = origin.specific_thrust * origin.rotation.col(2);
    if (poses_.empty() || initial_force.z() < .5 * settings_.gravity) return {};
    Eigen::Vector2d position_sum = Eigen::Vector2d::Zero(), acceleration_sum = Eigen::Vector2d::Zero();
    double squared_position_sum = 0., cross_sum = 0., oldest = last_time_;
    int samples = 0;
    for (const auto &pose : poses_)
    {
      if (pose.timestamp < last_time_ - settings_.intent_window || pose.rotation(2, 2) < .5) continue;
      const Eigen::Vector2d displacement = (pose.position - origin.position).head<2>();
      const Eigen::Vector2d acceleration =
          settings_.gravity * pose.rotation.col(2).head<2>() / pose.rotation(2, 2);
      position_sum += displacement;
      acceleration_sum += acceleration;
      squared_position_sum += displacement.squaredNorm();
      cross_sum += displacement.dot(acceleration);
      oldest = std::min(oldest, pose.timestamp);
      ++samples;
    }
    if (samples < 8 || last_time_ - oldest < .75 * settings_.intent_window) return {};
    // 拟合 a_xy = b - k*p_xy。共享 k 使结果对世界系水平旋转不变。
    const double spread = squared_position_sum - position_sum.squaredNorm() / samples;
    const double cross = cross_sum - position_sum.dot(acceleration_sum) / samples;
    const double ridge = 2. * samples * settings_.position_std * settings_.position_std;
    const double stiffness = settings_.intent_restoring_trend
        ? std::clamp(-cross / (std::max(0., spread) + ridge), 0., 4.) : 0.;

    const Eigen::Vector3d direction = origin.rotation.col(2);
    const Eigen::Vector3d direction_rate = origin.rotation * origin.body_rate.cross(up);
    const double vertical_slope = -vertical_decay * (initial_force.z() - settings_.gravity);
    const double thrust_rate = (vertical_slope - origin.specific_thrust * direction_rate.z()) / direction.z();
    const Eigen::Vector2d initial_slope =
        (origin.specific_thrust * direction_rate + thrust_rate * direction).head<2>();
    const double initial_yaw_input = (origin.rotational_input + coupling(origin.body_rate)).z();
    const auto yawRate = [&](double time) {
      return origin.body_rate.z() - initial_yaw_input * std::expm1(-yaw_input_decay * time) / yaw_input_decay;
    };

    const int substeps = std::max(1, static_cast<int>(std::ceil(step / settings_.integration_step)));
    const double dt = step / substeps;
    auto forecast = origin;
    forecast.restoring_rate_squared = stiffness;
    std::vector<DynamicsState> result;
    result.reserve(count);
    for (int index = 0; index < count; ++index)
    {
      ForceSample end;
      for (int substep = 0; substep < substeps; ++substep)
      {
        const double time = index * step + (substep + 1) * dt;
        const double midpoint = time - .5 * dt;
        const Eigen::Vector3d acceleration = sampleForce(midpoint, stiffness, initial_force,
            origin.velocity.head<2>(), initial_slope, settings_.gravity).force - settings_.gravity * up;
        forecast.position += dt * forecast.velocity + .5 * dt * dt * acceleration;
        forecast.velocity += dt * acceleration;
        end = sampleForce(time, stiffness, initial_force, origin.velocity.head<2>(), initial_slope, settings_.gravity);
        // 最短倾转更新推力轴，再沿机体推力轴推进偏航。
        const auto tilt = Eigen::Quaterniond::FromTwoVectors(forecast.rotation.col(2), end.force);
        forecast.rotation = tilt.toRotationMatrix() * forecast.rotation * rotationExp(dt * yawRate(midpoint) * up);
      }
      const double time = (index + 1) * step;
      forecast.specific_thrust = end.force.norm();
      const Eigen::Vector3d z = end.force / forecast.specific_thrust;
      const double stretch = end.slope.dot(z) / forecast.specific_thrust;
      const Eigen::Vector3d z_rate = end.slope / forecast.specific_thrust - stretch * z;
      const Eigen::Vector3d tilt_rate = z.cross(z_rate);
      const double yaw = yawRate(time);
      const Eigen::Vector3d world_alpha = z.cross(end.curvature / forecast.specific_thrust) -
          2. * stretch * tilt_rate + yaw * z_rate + initial_yaw_input * std::exp(-yaw_input_decay * time) * z;
      forecast.body_rate = forecast.rotation.transpose() * (tilt_rate + yaw * z);
      forecast.rotational_input = forecast.rotation.transpose() * world_alpha - coupling(forecast.body_rate);
      result.push_back(forecast);
    }
    return result;
  }
}

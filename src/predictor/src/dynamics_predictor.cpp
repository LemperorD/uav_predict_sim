/// @file
/// @brief 刚体动力学积分与仅用位姿观测的误差状态卡尔曼滤波。

#include "predictor/dynamics_predictor.hpp"

#include <algorithm>
#include <Eigen/Cholesky>

namespace predictor
{
  namespace
  {
    // 误差状态依次为位置、速度、右乘姿态扰动、机体系角速度、单位质量推力、旋转输入。
    constexpr int position_index = 0, velocity_index = 3, attitude_index = 6;
    constexpr int rate_index = 9, thrust_index = 12, input_index = 13;
    const Eigen::Vector3d up = Eigen::Vector3d::UnitZ();

    Eigen::Matrix3d skew(const Eigen::Vector3d &v)
    {
      return (Eigen::Matrix3d() << 0., -v.z(), v.y(), v.z(), 0., -v.x(), -v.y(), v.x(), 0.).finished();
    }
  }

  Eigen::Matrix3d rotationExp(const Eigen::Vector3d &vector)
  {
    const double angle = vector.norm();
    if (angle == 0.0) return Eigen::Matrix3d::Identity();
    return Eigen::AngleAxisd(angle, vector / angle).toRotationMatrix();
  }

  Eigen::Vector3d rotationLog(const Eigen::Matrix3d &rotation)
  {
    const Eigen::AngleAxisd angle_axis(rotation);
    return angle_axis.angle() * angle_axis.axis();
  }

  DynamicsPredictor::DynamicsPredictor(DynamicsSettings settings) : settings_(settings)
  {
    for (const double value : {settings.gravity, settings.position_std, settings.attitude_std,
                               settings.thrust_diffusion, settings.angular_input_diffusion,
                               settings.integration_step})
      if (!std::isfinite(value) || value <= 0)
        throw std::invalid_argument("Dynamics scales and integration step must be positive");
    if (!std::isfinite(settings.warmup) || settings.warmup < 0 ||
        (settings.inertia_ratio && (!settings.inertia_ratio->allFinite() ||
                                    (settings.inertia_ratio->array() <= 0).any())))
      throw std::invalid_argument("Invalid dynamics warmup or inertia ratio");
    reset();
  }

  void DynamicsPredictor::reset()
  {
    state_ = {};
    // 先用悬停所需推力作为先验，后续观测会修正这一未知输入。
    state_.specific_thrust = settings_.gravity;
    first_time_.reset();
    covariance_.setZero();
    covariance_.diagonal() << Eigen::Vector3d::Constant(settings_.position_std * settings_.position_std),
        Eigen::Vector3d::Constant(4.), Eigen::Vector3d::Constant(settings_.attitude_std * settings_.attitude_std),
        Eigen::Vector3d::Ones(), 4., Eigen::Vector3d::Ones();
  }

  Eigen::Vector3d DynamicsPredictor::coupling(const Eigen::Vector3d &rate) const
  {
    if (!settings_.inertia_ratio) return Eigen::Vector3d::Zero();
    const auto &diagonal = *settings_.inertia_ratio;
    // 按刚体欧拉方程，从逆惯量乘以力矩的结果中扣除陀螺耦合项。
    return -rate.cross(diagonal.cwiseProduct(rate)).cwiseQuotient(diagonal);
  }

  void DynamicsPredictor::advance(DynamicsState &state, double dt) const
  {
    // 在积分子步的中点估算推力方向和陀螺耦合项。
    const Eigen::Vector3d initial_alpha = state.rotational_input + coupling(state.body_rate);
    const Eigen::Vector3d middle_rate = state.body_rate + .5 * dt * initial_alpha;
    const Eigen::Matrix3d middle_rotation =
        state.rotation * rotationExp(.5 * dt * state.body_rate + .125 * dt * dt * initial_alpha);
    // 机体推力沿 +Z 轴，重力沿世界 Z 轴向下。
    const Eigen::Vector3d acceleration = state.specific_thrust * middle_rotation.col(2)
                                      - settings_.gravity * up;
    state.position += dt * state.velocity + .5 * dt * dt * acceleration;
    state.velocity += dt * acceleration;
    state.rotation *= rotationExp(dt * middle_rate);
    state.body_rate += dt * (state.rotational_input + coupling(middle_rate));
  }

  void DynamicsPredictor::propagateCovariance(double dt)
  {
    // 在 16 维局部误差状态上对连续动力学方程做线性化。
    Covariance derivative = Covariance::Zero();
    derivative.block<3, 3>(position_index, velocity_index).setIdentity();
    derivative.block<3, 3>(velocity_index, attitude_index) =
        -state_.specific_thrust * state_.rotation * skew(up);
    derivative.block<3, 1>(velocity_index, thrust_index) = state_.rotation.col(2);
    derivative.block<3, 3>(attitude_index, attitude_index) = -skew(state_.body_rate);
    derivative.block<3, 3>(attitude_index, rate_index).setIdentity();
    derivative.block<3, 3>(rate_index, input_index).setIdentity();
    if (settings_.inertia_ratio)
    {
      const auto &j = *settings_.inertia_ratio;
      derivative.block<3, 3>(rate_index, rate_index) =
          j.cwiseInverse().asDiagonal() *
          (skew(j.cwiseProduct(state_.body_rate)) - skew(state_.body_rate) * j.asDiagonal());
    }

    // 对状态转移矩阵指数做二阶近似，并用中点矩阵离散化过程噪声。
    const Covariance transition = Covariance::Identity() + dt * derivative
                                + .5 * dt * dt * derivative * derivative;
    Covariance diffusion = Covariance::Zero();
    diffusion.diagonal().segment<3>(velocity_index).setConstant(.0025);
    diffusion.diagonal().segment<3>(rate_index).setConstant(.0025);
    diffusion(thrust_index, thrust_index) = settings_.thrust_diffusion * settings_.thrust_diffusion;
    diffusion.diagonal().segment<3>(input_index).setConstant(
        settings_.angular_input_diffusion * settings_.angular_input_diffusion);
    const Covariance midpoint = Covariance::Identity() + .5 * dt * derivative;
    covariance_ = transition * covariance_ * transition.transpose()
                + dt * midpoint * diffusion * midpoint.transpose();
  }

  void DynamicsPredictor::update(const Observation &observation)
  {
    observation.validate();
    if (!observation.orientation || !observation.orientation->coeffs().allFinite() ||
        observation.orientation->norm() < 1e-12)
      throw std::invalid_argument("Dynamics requires a finite nonzero orientation");
    const Eigen::Matrix3d observed = observation.orientation->normalized().toRotationMatrix();
    if (!first_time_)
    {
      // 首帧只初始化位置、姿态和时间，其余分量从先验开始估计。
      first_time_ = last_time_ = observation.timestamp;
      state_.position = observation.position;
      state_.rotation = observed;
      return;
    }
    const double elapsed = observation.timestamp - last_time_;
    if (elapsed <= 0) throw std::invalid_argument("Dynamics timestamps must increase");
    // 将两帧之间的时间均分，保证每次积分不超过配置的最大步长。
    const int substeps = std::max(1, static_cast<int>(std::ceil(elapsed / settings_.integration_step)));
    for (int substep = 0; substep < substeps; ++substep)
    {
      // 先在当前状态处线性化并推进协方差，再用相同步长积分状态。
      propagateCovariance(elapsed / substeps);
      advance(state_, elapsed / substeps);
    }

    using PoseError = Eigen::Matrix<double, 6, 1>;
    using PoseCovariance = Eigen::Matrix<double, 6, 6>;
    // 位置残差用世界坐标的差值，姿态残差用右乘局部旋转的对数映射。
    const PoseError innovation = (PoseError() << observation.position - state_.position,
                                   rotationLog(state_.rotation.transpose() * observed)).finished();
    Eigen::Matrix<double, 6, 16> observation_matrix = Eigen::Matrix<double, 6, 16>::Zero();
    observation_matrix.block<3, 3>(0, position_index).setIdentity();
    observation_matrix.block<3, 3>(3, attitude_index).setIdentity();
    PoseCovariance noise = PoseCovariance::Zero();
    noise.diagonal().head<3>().setConstant(settings_.position_std * settings_.position_std);
    noise.diagonal().tail<3>().setConstant(settings_.attitude_std * settings_.attitude_std);
    const PoseCovariance innovation_covariance =
        observation_matrix * covariance_ * observation_matrix.transpose() + noise;
    // 利用状态间的交叉协方差，从位姿残差推断速度、角速度和未知输入的修正量。
    const Eigen::Matrix<double, 16, 6> gain =
        innovation_covariance.ldlt().solve(observation_matrix * covariance_).transpose();
    // 位置、速度等分量用加法修正，姿态用右乘旋转修正。
    const Eigen::Matrix<double, 16, 1> correction = gain * innovation;
    state_.position += correction.segment<3>(position_index);
    state_.velocity += correction.segment<3>(velocity_index);
    state_.rotation *= rotationExp(correction.segment<3>(attitude_index));
    state_.body_rate += correction.segment<3>(rate_index);
    state_.specific_thrust = std::clamp(state_.specific_thrust + correction[thrust_index],
                                        0., 3. * settings_.gravity);
    state_.rotational_input += correction.segment<3>(input_index);

    // 先用 Joseph 形式更新协方差，再将姿态误差基准移到修正后的旋转。
    const Covariance residual = Covariance::Identity() - gain * observation_matrix;
    covariance_ = residual * covariance_ * residual.transpose() + gain * noise * gain.transpose();
    Covariance reset_jacobian = Covariance::Identity();
    reset_jacobian.block<3, 3>(attitude_index, attitude_index) -=
        .5 * skew(correction.segment<3>(attitude_index));
    covariance_ = reset_jacobian * covariance_ * reset_jacobian.transpose();
    covariance_ = .5 * (covariance_ + covariance_.transpose()).eval();
    last_time_ = observation.timestamp;
  }

  bool DynamicsPredictor::ready() const
  {
    return first_time_ && last_time_ - *first_time_ + 1e-9 >= settings_.warmup;
  }

  DynamicsState DynamicsPredictor::state() const
  {
    if (!first_time_) throw std::logic_error("Dynamics has no observations");
    return state_;
  }

  std::vector<DynamicsState> DynamicsPredictor::predictStates(double step, int count) const
  {
    validateHorizon(step, count);
    if (!ready()) throw std::logic_error("Dynamics is warming up");
    if (step * count > 60.) throw std::invalid_argument("Dynamics horizon exceeds 60 seconds");
    // 复制当前估计用于向前积分，在整个预测期间保持单位质量推力固定。
    auto forecast = state_;
    // 默认把未来旋转输入设为零，积分仍从当前估计的机体系角速度开始。
    if (!settings_.hold_rotational_input) forecast.rotational_input.setZero();
    const int substeps = std::max(1, static_cast<int>(std::ceil(step / settings_.integration_step)));
    std::vector<DynamicsState> result;
    result.reserve(count);
    for (int i = 0; i < count; ++i)
    {
      // 内部可细分多个积分子步，输出只取每个完整预测步长的终点。
      for (int substep = 0; substep < substeps; ++substep) advance(forecast, step / substeps);
      result.push_back(forecast);
    }
    return result;
  }

  PositionTrajectory DynamicsPredictor::predict(double step, int count) const
  {
    PositionTrajectory positions;
    for (const auto &forecast : predictStates(step, count)) positions.push_back(forecast.position);
    return positions;
  }

  Diagnostics DynamicsPredictor::diagnostics() const
  {
    Diagnostics result;
    if (first_time_)
    {
      result.position = state_.position;
      result.velocity = state_.velocity;
      result.angular_velocity = state_.body_rate;
      result.orientation = Eigen::Quaterniond(state_.rotation);
    }
    return result;
  }
}

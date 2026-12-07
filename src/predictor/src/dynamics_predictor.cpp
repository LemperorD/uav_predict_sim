/// @file
/// @brief 刚体动力学积分与仅用位姿观测的误差状态卡尔曼滤波。

#include "predictor/dynamics_predictor.hpp"

#include <algorithm>
#include <Eigen/Cholesky>
#include <Eigen/QR>

namespace predictor
{
  namespace
  {
    // 误差状态依次为位置、速度、右乘姿态扰动、机体系角速度、单位质量推力、旋转输入。
    constexpr int position_index = 0, velocity_index = 3, attitude_index = 6;
    constexpr int rate_index = 9, thrust_index = 12, input_index = 13;
    const Eigen::Vector3d up = Eigen::Vector3d::UnitZ();

    // @brief 将三维向量转换为对应的反对称矩阵。
    Eigen::Matrix3d skew(const Eigen::Vector3d &v)
    {
      return (Eigen::Matrix3d() << 0., -v.z(), v.y(), v.z(), 0., -v.x(), -v.y(), v.x(), 0.).finished();
    }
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
    for (double value : {settings.derivative_window, settings.derivative_jerk_penalty,
                         settings.thrust_decay_time, settings.rotational_input_decay_time,
                         settings.intent_window})
      if (!std::isfinite(value) || value < 0.)
        throw std::invalid_argument("Dynamics fitting and decay scales must be nonnegative");
    for (double weight : {settings.thrust_derivative_weight, settings.rotational_derivative_weight})
      if (!std::isfinite(weight) || weight < 0. || weight > 1.)
        throw std::invalid_argument("Dynamics derivative weights must be in [0, 1]");
    reset();
  }

  void DynamicsPredictor::reset()
  {
    state_ = {};
    // 先用悬停所需推力作为先验，后续观测会修正这一未知输入。
    state_.specific_thrust = settings_.gravity;
    first_time_.reset();
    poses_.clear();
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

  void DynamicsPredictor::advance(DynamicsState &state, double dt, double thrust_retention,
                                  double rotation_retention) const
  {
    // 在积分子步的中点估算推力方向和陀螺耦合项。
    const Eigen::Vector3d initial_alpha = state.rotational_input + coupling(state.body_rate);
    const Eigen::Vector3d middle_rate = state.body_rate + .5 * dt * initial_alpha;
    const Eigen::Matrix3d middle_rotation =
        state.rotation * rotationExp(.5 * dt * state.body_rate + .125 * dt * dt * initial_alpha);
    // 机体推力沿 +Z 轴，重力沿世界 Z 轴向下。
    const double middle_thrust = state.specific_thrust +
        (settings_.gravity - state.specific_thrust) * (1. - thrust_retention);
    const Eigen::Vector3d acceleration = middle_thrust * middle_rotation.col(2) - settings_.gravity * up;
    state.position += dt * state.velocity + .5 * dt * dt * acceleration;
    state.velocity += dt * acceleration;
    state.rotation *= rotationExp(dt * middle_rate);
    state.body_rate += dt * (rotation_retention * state.rotational_input + coupling(middle_rate));
    // 衰减因子对应半步，平方后得到子步终点处的输入。
    state.specific_thrust += (settings_.gravity - state.specific_thrust) *
                             (1. - thrust_retention * thrust_retention);
    state.rotational_input *= rotation_retention * rotation_retention;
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
      rememberPose(observation, observed);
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
    rememberPose(observation, observed);
  }

  void DynamicsPredictor::rememberPose(const Observation &observation, const Eigen::Matrix3d &rotation)
  {
    const bool refine = settings_.thrust_derivative_weight > 0. || settings_.rotational_derivative_weight > 0.;
    const double window = std::max(settings_.intent_window, refine ? settings_.derivative_window : 0.);
    if (window == 0.) return;
    poses_.push_back({observation.timestamp, observation.position, rotation});
    while (poses_.front().timestamp < observation.timestamp - window)
      poses_.pop_front();
  }

  void DynamicsPredictor::refineInputs(DynamicsState &state) const
  {
    if (poses_.size() < 4 || settings_.derivative_window == 0. ||
        (settings_.thrust_derivative_weight == 0. && settings_.rotational_derivative_weight == 0.))
      return;
    const auto &origin = poses_.back();
    const double scale = settings_.derivative_window;
    Eigen::MatrixXd design(poses_.size() + 1, 4);
    Eigen::Matrix<double, Eigen::Dynamic, 6> samples(poses_.size() + 1, 6);
    Eigen::Index count = 0;
    double time = 0.;
    for (auto pose = poses_.rbegin(); pose != poses_.rend(); ++pose)
    {
      if (pose->timestamp < origin.timestamp - scale) break;
      const Eigen::Vector3d angle = rotationLog(origin.rotation.transpose() * pose->rotation);
      // 近半周时局部旋转向量存在分支切换，限制拟合在同一局部坐标内。
      if (angle.norm() >= 2.8) break;
      time = (pose->timestamp - origin.timestamp) / scale;
      design.row(count) << 1., time, .5 * time * time, time * time * time / 6.;
      samples.row(count) << (pose->position - origin.position).transpose(), angle.transpose();
      ++count;
    }
    // 样本太少或观察时间太短时，二阶导数主要受测量噪声影响。
    if (count < 4 || time > -.6) return;
    design.row(count) << 0., 0., 0., std::sqrt(count * settings_.derivative_jerk_penalty);
    samples.row(count).setZero();
    const auto fit = design.topRows(count + 1).colPivHouseholderQr();
    if (fit.rank() < 4) return;
    const Eigen::Matrix<double, 4, 6> coefficients = fit.solve(samples.topRows(count + 1));
    const Eigen::Matrix<double, 6, 1> acceleration = coefficients.row(2).transpose() / (scale * scale);
    if (!acceleration.allFinite()) return;

    // 在窗口右端读取二阶导数，并把平动加速度投影到当前推力方向。
    const double thrust = std::clamp(state.rotation.col(2).dot(acceleration.head<3>() + settings_.gravity * up),
                                     0., 3. * settings_.gravity);
    // 在局部旋转角较小的窗口内，将二阶导数换到估计机体系。
    const Eigen::Vector3d input = state.rotation.transpose() * origin.rotation * acceleration.tail<3>()
                                - coupling(state.body_rate);
    // 两种估计使用相同观测。仅修正预测起点，避免当作独立测量重复更新协方差。
    state.specific_thrust += settings_.thrust_derivative_weight * (thrust - state.specific_thrust);
    state.rotational_input += settings_.rotational_derivative_weight * (input - state.rotational_input);
  }

  bool DynamicsPredictor::ready() const
  {
    return first_time_ && last_time_ - *first_time_ + 1e-9 >= settings_.warmup;
  }

  DynamicsState DynamicsPredictor::state() const
  {
    if (!first_time_) throw std::logic_error("Dynamics has no observations");
    auto estimate = state_;
    refineInputs(estimate);
    return estimate;
  }

  std::vector<DynamicsState> DynamicsPredictor::predictStates(double step, int count) const
  {
    validateHorizon(step, count);
    if (!ready()) throw std::logic_error("Dynamics is warming up");
    if (step * count > 60.) throw std::invalid_argument("Dynamics horizon exceeds 60 seconds");
    auto forecast = state();
    if (settings_.intent_window > 0.)
    {
      auto intent = predictIntentStates(forecast, step, count);
      if (!intent.empty()) return intent;
    }
    // 启用衰减时沿用当前输入。时间常数为零时使用原有的保持或归零行为。
    if (settings_.rotational_input_decay_time == 0. && !settings_.hold_rotational_input)
      forecast.rotational_input.setZero();
    const int substeps = std::max(1, static_cast<int>(std::ceil(step / settings_.integration_step)));
    const double dt = step / substeps;
    const double thrust_retention = settings_.thrust_decay_time > 0.
        ? std::exp(-.5 * dt / settings_.thrust_decay_time) : 1.;
    const double rotation_retention = settings_.rotational_input_decay_time > 0.
        ? std::exp(-.5 * dt / settings_.rotational_input_decay_time) : 1.;
    std::vector<DynamicsState> result;
    result.reserve(count);
    for (int i = 0; i < count; ++i)
    {
      // 内部可细分多个积分子步，输出只取每个完整预测步长的终点。
      for (int substep = 0; substep < substeps; ++substep)
        advance(forecast, dt, thrust_retention, rotation_retention);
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

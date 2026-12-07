/// @file
/// @brief 高斯过程的位姿特征、后验均值与预测协方差。

#include "predictor/gaussian_predictor.hpp"

#include <Eigen/Cholesky>
#include <fstream>

namespace predictor
{
  namespace
  {
    constexpr int base_input_count = GaussianInput::RowsAtCompileTime;

    std::string_view gaussianName(GaussianMode mode)
    {
      switch (mode)
      {
        case GaussianMode::pose: return "gpr";
        case GaussianMode::dynamics: return "dynamics_gp";
        case GaussianMode::intent: return "dynamics_intent_gp";
        case GaussianMode::conditioned_intent: return "dynamics_intent_conditioned_gp";
      }
      throw std::invalid_argument("Unknown Gaussian mode");
    }

    template<class Matrix>
    void readMatrix(std::istream &stream, Matrix &matrix)
    {
      for (Eigen::Index row = 0; row < matrix.rows(); ++row)
        for (Eigen::Index column = 0; column < matrix.cols(); ++column)
          if (!(stream >> matrix(row, column)) || !std::isfinite(matrix(row, column)))
            throw std::runtime_error("Malformed Gaussian model coefficients");
    }

    Eigen::Matrix3d rightJacobian(const Eigen::Vector3d &rotation)
    {
      Eigen::Matrix3d cross;
      cross << 0., -rotation.z(), rotation.y(), rotation.z(), 0., -rotation.x(),
               -rotation.y(), rotation.x(), 0.;
      const double angle = rotation.norm();
      // 旋转角接近零时用泰勒展开，避免三角函数相减损失精度。
      if (angle < 1e-5) return Eigen::Matrix3d::Identity() - .5 * cross + cross * cross / 6.;
      return Eigen::Matrix3d::Identity() - (1. - std::cos(angle)) / (angle * angle) * cross
           + (angle - std::sin(angle)) / (angle * angle * angle) * cross * cross;
    }
  }

  std::optional<GaussianMode> gaussianMode(std::string_view method)
  {
    for (const auto mode : {GaussianMode::pose, GaussianMode::dynamics, GaussianMode::intent,
                            GaussianMode::conditioned_intent})
      if (method == gaussianName(mode)) return mode;
    return std::nullopt;
  }

  GaussianFeatures::GaussianFeatures(bool dynamics_residual, DynamicsSettings settings)
      : GaussianFeatures(dynamics_residual ? GaussianMode::dynamics : GaussianMode::pose, settings) {}

  GaussianFeatures::GaussianFeatures(GaussianMode mode, DynamicsSettings settings)
      : mode_(mode), settings_(settings)
  {
    if ((mode_ == GaussianMode::intent || mode_ == GaussianMode::conditioned_intent) &&
        settings_.intent_window == 0.)
      settings_.intent_window = DynamicsSettings::default_intent_window;
  }

  void GaussianFeatures::update(const Observation &observation)
  {
    observation.validate();
    if (!observation.orientation || !observation.orientation->coeffs().allFinite() ||
        observation.orientation->norm() < 1e-12)
      throw std::invalid_argument("Gaussian prediction requires pose observations");
    if (!poses_.empty() && observation.timestamp <= poses_.back().timestamp)
      throw std::invalid_argument("Gaussian observations must increase in time");
    poses_.push_back(observation);
    // 保留预热边界处或紧邻边界之前的观测，使历史窗口覆盖预热时长。
    while (poses_.size() > 2 &&
           poses_[1].timestamp <= observation.timestamp - settings_.warmup + 1e-9)
      poses_.pop_front();
  }

  void GaussianFeatures::reset()
  {
    poses_.clear();
  }

  bool GaussianFeatures::ready() const
  {
    return poses_.size() >= 2 &&
           poses_.back().timestamp - poses_.front().timestamp + 1e-9 >= settings_.warmup;
  }

  std::vector<GaussianFeature> GaussianFeatures::future(double step, int count) const
  {
    if (!ready()) throw std::logic_error("Gaussian pose history is warming up");
    std::vector<GaussianFeature> result;
    result.reserve(count);
    if (mode_ != GaussianMode::pose)
    {
      // dynamics_gp 先用刚体模型生成参考轨迹，高斯过程再逐时刻修正参考位姿。
      // 将窗口内的位姿重新输入动力学滤波器，沿用训练时的历史范围。
      DynamicsPredictor dynamics(settings_);
      for (const auto &pose : poses_) dynamics.update(pose);
      const auto current = dynamics.state();
      const auto nominal = dynamics.predictStates(step, count);
      for (int i = 0; i < count; ++i)
      {
        const auto &state = nominal[i];
        GaussianFeature point;
        point.reference_position = state.position;
        point.reference_rotation = state.rotation;
        point.restoring_rate_squared = state.restoring_rate_squared;
        // 用当前滤波位姿作为基准，描述动力学外推的位移和相对旋转。
        point.input << state.position - current.position,
            rotationLog(current.rotation.transpose() * state.rotation),
            state.velocity, state.body_rate, (i + 1) * step;
        result.push_back(point);
      }
    }
    else
    {
      // gpr 直接用历史首尾的位姿变化和近期速率描述运动，以最后一帧为参考位姿。
      const auto &first = poses_.front();
      const auto &last = poses_.back();
      const auto rotation = last.orientation->normalized().toRotationMatrix();
      const Eigen::Vector3d displacement = last.position - first.position;
      const Eigen::Vector3d turn =
          rotationLog(first.orientation->normalized().toRotationMatrix().transpose() * rotation);
      // 尽量取最近半秒内的较早位姿，用两帧的差分估计近期运动速率。
      const auto recent = std::lower_bound(poses_.begin(), poses_.end() - 1, last.timestamp - .5,
          [](const Observation &pose, double time) { return pose.timestamp < time; });
      const double short_duration = last.timestamp - recent->timestamp;
      const Eigen::Vector3d recent_velocity = (last.position - recent->position) / short_duration;
      const Eigen::Vector3d recent_rate = rotationLog(
          recent->orientation->normalized().toRotationMatrix().transpose() * rotation) / short_duration;
      for (int i = 0; i < count; ++i)
      {
        GaussianFeature point;
        point.reference_position = last.position;
        point.reference_rotation = rotation;
        // 同一历史窗口的运动特征保持固定，预测提前量区分各个未来时刻。
        point.input << displacement, turn, recent_velocity, recent_rate, (i + 1) * step;
        result.push_back(point);
      }
    }
    return result;
  }

  GaussianPredictor::GaussianPredictor(const std::string &weights, bool dynamics_residual,
                                       DynamicsSettings settings)
      : GaussianPredictor(weights, dynamics_residual ? GaussianMode::dynamics : GaussianMode::pose, settings) {}

  GaussianPredictor::GaussianPredictor(const std::string &weights, GaussianMode mode, DynamicsSettings settings)
      : features_(mode, settings)
  {
    std::ifstream stream(weights);
    std::string version, kind;
    int rows = 0;
    double history = 0.;
    if (!(stream >> version >> kind >> rows >> length_ >> scatter_ >> history) ||
        version != "uav-gp-v1" || kind != gaussianName(mode) ||
        rows < 2 || rows > 2048 || !std::isfinite(length_) || length_ <= 0. ||
        !std::isfinite(scatter_) || scatter_ < 0. || !std::isfinite(history) ||
        std::abs(history - settings.warmup) > 1e-6)
      throw std::invalid_argument("Gaussian weights/configuration mismatch: " + weights);

    // 按导出顺序读取归一化参数、输出协方差和核矩阵分解结果。
    const int input_count = base_input_count + (mode == GaussianMode::conditioned_intent);
    center_.resize(input_count);
    scale_.resize(input_count);
    inputs_.resize(rows, input_count);
    coefficients_.resize(rows, 6);
    lower_.resize(rows, rows);
    readMatrix(stream, center_);
    readMatrix(stream, scale_);
    readMatrix(stream, output_center_);
    readMatrix(stream, output_covariance_);
    readMatrix(stream, inputs_);
    readMatrix(stream, coefficients_);
    readMatrix(stream, lower_);
    if ((scale_.array() <= 0.).any() || (lower_.diagonal().array() <= 0.).any() ||
        !output_covariance_.isApprox(output_covariance_.transpose()) ||
        Eigen::LLT<PoseCovariance>(output_covariance_).info() != Eigen::Success)
      throw std::invalid_argument("Invalid Gaussian covariance or feature scales");
  }

  void GaussianPredictor::update(const Observation &observation) { features_.update(observation); }
  void GaussianPredictor::reset() { features_.reset(); }
  bool GaussianPredictor::ready() const { return features_.ready(); }

  Eigen::VectorXd GaussianPredictor::normalize(const GaussianFeature &point) const
  {
    Eigen::VectorXd input(center_.size());
    input.head<base_input_count>() = point.input;
    if (input.size() > base_input_count) input[base_input_count] = point.restoring_rate_squared;
    return (input - center_).cwiseQuotient(scale_);
  }

  Eigen::VectorXd GaussianPredictor::kernelVector(const Eigen::Ref<const Eigen::VectorXd> &normalized) const
  {
    // 计算查询点与各训练样本之间的单位幅值平方指数核。
    return (-.5 / (length_ * length_) *
            (inputs_.rowwise() - normalized.transpose()).rowwise().squaredNorm().array()).exp();
  }

  std::vector<GaussianPose> GaussianPredictor::predictPoses(double step, int count) const
  {
    validateHorizon(step, count);
    std::vector<GaussianPose> result;
    result.reserve(count);
    for (const auto &point : features_.future(step, count))
    {
      // 沿用训练集的均值和尺度，再按核相似度求六维位姿修正量的后验均值。
      const Eigen::VectorXd kernel = kernelVector(normalize(point));
      const Eigen::Matrix<double, 6, 1> mean = output_center_ + coefficients_.transpose() * kernel;
      // 解下三角方程得到 L⁻¹k，其平方范数给出后验方差的减少量。
      const Eigen::VectorXd projected = lower_.triangularView<Eigen::Lower>().solve(kernel);
      const double variance = std::max(0., 1. - projected.squaredNorm()) + scatter_;
      // 用右雅可比矩阵将旋转协方差从参考位姿的切空间转换到预测均值处。
      PoseCovariance recenter = PoseCovariance::Identity();
      recenter.bottomRightCorner<3, 3>() = rightJacobian(mean.tail<3>());
      // 世界系位置用加法修正，姿态用参考旋转右乘局部修正量。
      result.push_back({point.reference_position + mean.head<3>(),
                        Eigen::Quaterniond(point.reference_rotation * rotationExp(mean.tail<3>())),
                        variance * recenter * output_covariance_ * recenter.transpose()});
    }
    return result;
  }

  Eigen::MatrixXd GaussianPredictor::predictJointCovariance(double step, int count) const
  {
    validateHorizon(step, count);
    const auto points = features_.future(step, count);
    Eigen::MatrixXd normalized(center_.size(), count);
    Eigen::MatrixXd kernels(inputs_.rows(), count);
    std::vector<PoseCovariance> recenter(count, PoseCovariance::Identity());
    for (int i = 0; i < count; ++i)
    {
      normalized.col(i) = normalize(points[i]);
      kernels.col(i) = kernelVector(normalized.col(i));
      const Eigen::Matrix<double, 6, 1> mean = output_center_ + coefficients_.transpose() * kernels.col(i);
      recenter[i].bottomRightCorner<3, 3>() = rightJacobian(mean.tail<3>());
    }
    // 同时求解所有预测点的三角方程，用列向量内积计算跨时刻的协方差修正量。
    const Eigen::MatrixXd projected = lower_.triangularView<Eigen::Lower>().solve(kernels);
    Eigen::MatrixXd joint(6 * count, 6 * count);
    for (int i = 0; i < count; ++i)
      for (int j = 0; j <= i; ++j)
      {
        const double distance = (normalized.col(i) - normalized.col(j)).squaredNorm();
        double covariance = std::exp(-.5 * distance / (length_ * length_))
                          - projected.col(i).dot(projected.col(j));
        // 独立的观测散布只加到同一时刻对应的对角子块。
        if (i == j) covariance = std::max(0., covariance) + scatter_;
        const PoseCovariance block = covariance * recenter[i] * output_covariance_ * recenter[j].transpose();
        joint.block<6, 6>(6 * i, 6 * j) = block;
        if (i != j) joint.block<6, 6>(6 * j, 6 * i) = block.transpose();
      }
    return joint;
  }

  PositionTrajectory GaussianPredictor::predict(double step, int count) const
  {
    PositionTrajectory positions;
    for (const auto &pose : predictPoses(step, count)) positions.push_back(pose.position);
    return positions;
  }
}

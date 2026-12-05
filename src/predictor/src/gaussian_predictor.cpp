/// @file
/// @brief Gaussian pose features, posterior means and forecast covariance.

#include "predictor/gaussian_predictor.hpp"

#include <Eigen/Cholesky>
#include <fstream>

namespace predictor
{
  namespace
  {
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
      // Use the Taylor expansion near zero to avoid cancellation in the trigonometric form.
      if (angle < 1e-5) return Eigen::Matrix3d::Identity() - .5 * cross + cross * cross / 6.;
      return Eigen::Matrix3d::Identity() - (1. - std::cos(angle)) / (angle * angle) * cross
           + (angle - std::sin(angle)) / (angle * angle * angle) * cross * cross;
    }
  }

  GaussianFeatures::GaussianFeatures(bool dynamics_residual, DynamicsSettings settings)
      : dynamics_residual_(dynamics_residual), settings_(settings) {}

  void GaussianFeatures::update(const Observation &observation)
  {
    observation.validate();
    if (!observation.orientation || !observation.orientation->coeffs().allFinite() ||
        observation.orientation->norm() < 1e-12)
      throw std::invalid_argument("Gaussian prediction requires pose observations");
    if (!poses_.empty() && observation.timestamp <= poses_.back().timestamp)
      throw std::invalid_argument("Gaussian observations must increase in time");
    poses_.push_back(observation);
    // Keep the pose at or just before the warm-up boundary so the retained span stays long enough.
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
    if (dynamics_residual_)
    {
      // Replay exactly the same finite history used during model training.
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
        point.input << state.position - current.position,
            rotationLog(current.rotation.transpose() * state.rotation),
            state.velocity, state.body_rate, (i + 1) * step;
        result.push_back(point);
      }
    }
    else
    {
      const auto &first = poses_.front();
      const auto &last = poses_.back();
      const auto rotation = last.orientation->normalized().toRotationMatrix();
      const Eigen::Vector3d displacement = last.position - first.position;
      const Eigen::Vector3d turn =
          rotationLog(first.orientation->normalized().toRotationMatrix().transpose() * rotation);
      // Estimate recent rates over up to 0.5 s when possible, always using an earlier pose.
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
        point.input << displacement, turn, recent_velocity, recent_rate, (i + 1) * step;
        result.push_back(point);
      }
    }
    return result;
  }

  GaussianPredictor::GaussianPredictor(const std::string &weights, bool dynamics_residual,
                                       DynamicsSettings settings)
      : features_(dynamics_residual, settings)
  {
    std::ifstream stream(weights);
    std::string version, kind;
    int rows = 0;
    double history = 0.;
    if (!(stream >> version >> kind >> rows >> length_ >> scatter_ >> history) ||
        version != "uav-gp-v1" || kind != (dynamics_residual ? "dynamics_gp" : "gpr") ||
        rows < 2 || rows > 2048 || !std::isfinite(length_) || length_ <= 0. ||
        !std::isfinite(scatter_) || scatter_ < 0. || !std::isfinite(history) ||
        std::abs(history - settings.warmup) > 1e-6)
      throw std::invalid_argument("Gaussian weights/configuration mismatch: " + weights);

    // Load the normalization statistics, output scale and kernel factors in the export's order.
    inputs_.resize(rows, 13);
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

  Eigen::VectorXd GaussianPredictor::kernelVector(const GaussianInput &normalized) const
  {
    // Unit-amplitude squared-exponential kernel between the query and every training input.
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
      const GaussianInput normalized = (point.input - center_).cwiseQuotient(scale_);
      const Eigen::VectorXd kernel = kernelVector(normalized);
      const Eigen::Matrix<double, 6, 1> mean = output_center_ + coefficients_.transpose() * kernel;
      // L^-1 k gives the posterior variance reduction without inverting the training kernel.
      const Eigen::VectorXd projected = lower_.triangularView<Eigen::Lower>().solve(kernel);
      const double variance = std::max(0., 1. - projected.squaredNorm()) + scatter_;
      // Transport rotational covariance from the reference tangent space to the predicted mean.
      PoseCovariance recenter = PoseCovariance::Identity();
      recenter.bottomRightCorner<3, 3>() = rightJacobian(mean.tail<3>());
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
    Eigen::Matrix<double, 13, Eigen::Dynamic> normalized(13, count);
    Eigen::MatrixXd kernels(inputs_.rows(), count);
    std::vector<PoseCovariance> recenter(count, PoseCovariance::Identity());
    for (int i = 0; i < count; ++i)
    {
      normalized.col(i) = (points[i].input - center_).cwiseQuotient(scale_);
      kernels.col(i) = kernelVector(normalized.col(i));
      const Eigen::Matrix<double, 6, 1> mean = output_center_ + coefficients_.transpose() * kernels.col(i);
      recenter[i].bottomRightCorner<3, 3>() = rightJacobian(mean.tail<3>());
    }
    // Solve for all query times together so inner products give cross-time variance reductions.
    const Eigen::MatrixXd projected = lower_.triangularView<Eigen::Lower>().solve(kernels);
    Eigen::MatrixXd joint(6 * count, 6 * count);
    for (int i = 0; i < count; ++i)
      for (int j = 0; j <= i; ++j)
      {
        const double distance = (normalized.col(i) - normalized.col(j)).squaredNorm();
        double covariance = std::exp(-.5 * distance / (length_ * length_))
                          - projected.col(i).dot(projected.col(j));
        // Independent observation scatter contributes only to same-time blocks.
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

/// @file
/// @brief Position-only constant velocity and constant acceleration baselines.

#include "predictor/kinematic_predictor.hpp"

#include <Eigen/QR>

namespace predictor
{
  KinematicPredictor::KinematicPredictor(bool constant_acceleration)
      : constant_acceleration_(constant_acceleration) {}

  void KinematicPredictor::update(const Observation &observation)
  {
    observation.validate();
    if (!history_.empty() && observation.timestamp <= history_.back().timestamp)
      throw std::invalid_argument("Position observations must increase in time");
    history_.push_back(observation);
    // Retain a half-second window, with at least two samples for a linear fit.
    while (history_.size() > 2 && history_.front().timestamp < observation.timestamp - .5)
      history_.pop_front();
  }

  bool KinematicPredictor::ready() const
  {
    return history_.size() >= (constant_acceleration_ ? 3U : 2U);
  }

  PositionTrajectory KinematicPredictor::predict(double step, int count) const
  {
    validateHorizon(step, count);
    if (!ready()) throw std::logic_error("Insufficient positions to fit motion");
    const auto &last = history_.back();
    const double span = last.timestamp - history_.front().timestamp;
    const Eigen::Index order = constant_acceleration_ ? 3 : 2;
    Eigen::MatrixXd design(history_.size(), order);
    Eigen::Matrix<double, Eigen::Dynamic, 3> positions(history_.size(), 3);
    for (Eigen::Index i = 0; i < design.rows(); ++i)
    {
      // Anchor the fit at the latest sample and normalize elapsed time to [-1, 0].
      const double time = (history_[i].timestamp - last.timestamp) / span;
      design(i, 0) = 1.0;
      design(i, 1) = time;
      if (constant_acceleration_) design(i, 2) = .5 * time * time;
      positions.row(i) = (history_[i].position - last.position).transpose();
    }
    // Fit all three position axes using the same design matrix and a pivoted QR factorization.
    const Eigen::MatrixXd coefficients = design.colPivHouseholderQr().solve(positions);
    PositionTrajectory result;
    result.reserve(count);
    for (int i = 1; i <= count; ++i)
    {
      // Evaluate on the same normalized time axis, then restore the world position offset.
      const double time = i * step / span;
      Eigen::Vector3d position = last.position + coefficients.row(0).transpose()
                              + time * coefficients.row(1).transpose();
      if (constant_acceleration_) position += .5 * time * time * coefficients.row(2).transpose();
      result.push_back(position);
    }
    return result;
  }

  void KinematicPredictor::reset() { history_.clear(); }
}

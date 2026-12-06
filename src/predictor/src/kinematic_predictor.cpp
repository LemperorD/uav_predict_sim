/// @file
/// @brief 仅用位置观测的匀速与匀加速基线。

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
    // 优先保留最近半秒的观测，并至少留下两帧以供匀速拟合。
    while (history_.size() > 2 && history_.front().timestamp < observation.timestamp - .5)
      history_.pop_front();
  }

  bool KinematicPredictor::ready() const
  {
    // 匀速拟合有截距和线性项，需至少两帧。匀加速多一项，需至少三帧。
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
      // 将最新观测作为时间和位置的偏移基准，把历史时间缩放到 [-1, 0]。
      const double time = (history_[i].timestamp - last.timestamp) / span;
      design(i, 0) = 1.0;
      design(i, 1) = time;
      // CA 加入 ½t²，对应匀加速位移。CV 只用前两列，相当于加速度为零。
      if (constant_acceleration_) design(i, 2) = .5 * time * time;
      positions.row(i) = (history_[i].position - last.position).transpose();
    }
    // 三个坐标轴共用设计矩阵，用列主元 QR 分解做最小二乘拟合。
    // 系数对应归一化时间，外推时使用同一尺度，截距允许拟合位置偏离最新观测。
    const Eigen::MatrixXd coefficients = design.colPivHouseholderQr().solve(positions);
    PositionTrajectory result;
    result.reserve(count);
    for (int i = 1; i <= count; ++i)
    {
      // 在同一归一化时间轴上外推，再加回世界坐标下的位置偏移。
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

/// @file
/// @brief 六维 Pose-KF 的状态推进、观测修正和位置预测。

#include "predictor/Pose-KF.hpp"

namespace predictor
{
  PoseKF::PoseKF(PoseKFSettings settings)
      : settings_(settings)
  {
    if (!std::isfinite(settings.process_variance) || settings.process_variance < 0 ||
        !std::isfinite(settings.measurement_variance) || settings.measurement_variance <= 0 ||
        !std::isfinite(settings.gravity) || settings.gravity <= 0 ||
        (settings.world_up_sign != 1 && settings.world_up_sign != -1))
      throw std::invalid_argument("Invalid Pose-KF variances, gravity or world_up_sign");
  }

  void PoseKF::propagate(State &x, Covariance &p, double dt, const Eigen::Quaterniond &q) const
  {
    // 将机体推力轴转到世界坐标系，再减去悬停时抵消重力的分量。
    const Eigen::Vector3d axis = q * Eigen::Vector3d::UnitZ();
    const Eigen::Vector3d acceleration =
        settings_.world_up_sign * settings_.gravity * (axis - Eigen::Vector3d::UnitZ());
    // 按论文式（23）使用前向欧拉法，位置用更新前的速度推进。
    x.head<3>() += dt * x.tail<3>();
    x.tail<3>() += dt * acceleration;
    // 速度误差会在 dt 秒内传到位置误差，对应状态转移矩阵的右上角。
    Covariance f             = Covariance::Identity();
    f.topRightCorner<3, 3>() = dt * Eigen::Matrix3d::Identity();
    // 论文给出的 Gamma 是 6×1 向量，而过程噪声 Q 为 6×6 矩阵。
    // 将 Gamma 的六个分量放到对角线上，使 Gamma Q Gamma^T 维度匹配。
    State gamma = State::Ones();
    gamma.tail<3>() += dt * settings_.world_up_sign * axis;
    p = (f * p * f.transpose()).eval();
    p.diagonal() += settings_.process_variance * gamma.array().square().matrix();
    p = (0.5 * (p + p.transpose())).eval();
    if (!x.allFinite() || !p.allFinite()) throw std::overflow_error("Pose-KF propagation overflow");
  }

  void PoseKF::update(const Observation &o)
  {
    o.validate();
    if (timestamp_ && (o.timestamp <= *timestamp_ || !std::isfinite(o.timestamp - *timestamp_)))
      throw std::invalid_argument("Observation timestamps must be strictly increasing and finite");
    if (!o.orientation || !o.orientation->coeffs().allFinite() ||
                          !std::isfinite(o.orientation->norm()) || o.orientation->norm() < 1e-12)
      throw std::invalid_argument("Pose-KF requires a finite nonzero body-to-world quaternion");
    const Eigen::Quaterniond q = o.orientation->normalized();
    // 先在副本上计算，整次更新通过检查后再写回状态。
    State      x = state_;
    Covariance p = covariance_;
    if (!timestamp_)
    {
      x.setZero();
      x.head<3>() = o.position;  // 用首帧位姿初始化位置，速度从零开始。
      p.setIdentity();
    }
    else
    {
      propagate(x, p, o.timestamp - *timestamp_, q);
      const Eigen::Matrix3d r = settings_.measurement_variance * Eigen::Matrix3d::Identity();
      // 观测矩阵 H 只取位置分量。用 LDLT 分解解出卡尔曼增益，避免直接求逆。
      const Eigen::Matrix3d innovation = p.topLeftCorner<3, 3>() + r;
      const Eigen::Matrix<double, 6, 3> k =
          innovation.ldlt().solve(p.leftCols<3>().transpose()).transpose();
      // 位置残差经位置与速度的交叉协方差，同时修正对速度的估计。
      x += k * (o.position - x.head<3>());
      Covariance correction = Covariance::Identity();
      correction.leftCols<3>() -= k;
      // 用 Joseph 形式更新协方差，保留测量噪声贡献并改善数值稳定性。
      p = (correction * p * correction.transpose() + k * r * k.transpose()).eval();
      p = (0.5 * (p + p.transpose())).eval();
    }
    if (!x.allFinite() || !p.allFinite()) throw std::runtime_error("Nonfinite Pose-KF update");
    state_       = x;
    covariance_  = p;
    timestamp_   = o.timestamp;
    orientation_ = q;
    // 当前估计已更新，旧预测终点的协方差随之失效。
    forecast_covariance_.reset();
  }

  PositionTrajectory PoseKF::predict(double step, int count) const
  {
    validateHorizon(step, count);
    if (!timestamp_) throw std::logic_error("Pose-KF requires an observation before predicting");
    State              x = state_;
    Covariance         p = covariance_;
    PositionTrajectory result;
    result.reserve(count);
    for (int i = 0; i < count; ++i)
    {
      // 每个预测子步都使用最近一次观测到的姿态。
      propagate(x, p, step, orientation_);
      result.push_back(x.head<3>());
    }
    // 将末个预测点的位置协方差保存为诊断量。
    forecast_covariance_ = p.topLeftCorner<3, 3>();
    return result;
  }

  void PoseKF::reset()
  {
    timestamp_.reset();
    state_.setZero();
    covariance_.setIdentity();
    orientation_.setIdentity();
    forecast_covariance_.reset();
  }

  Diagnostics PoseKF::diagnostics() const
  {
    Diagnostics d;
    if (!timestamp_) return d;
    d.position = state_.head<3>();
    d.velocity = state_.tail<3>();
    d.orientation = orientation_;  // 直接沿用输入的观测姿态。
    // 滤波器估计位置和速度，姿态与角速度的协方差条目用 NaN 表示。
    Eigen::Matrix<double, 6, 6> pose =
        Eigen::Matrix<double, 6, 6>::Constant(Diagnostics::unavailable);
    Eigen::Matrix<double, 6, 6> twist = pose;
    pose.topLeftCorner<3, 3>()        = covariance_.topLeftCorner<3, 3>();
    twist.topLeftCorner<3, 3>()       = covariance_.bottomRightCorner<3, 3>();
    d.pose_covariance                 = pose;
    d.twist_covariance                = twist;
    d.forecast_endpoint_covariance    = forecast_covariance_;
    return d;
  }
}  // namespace predictor

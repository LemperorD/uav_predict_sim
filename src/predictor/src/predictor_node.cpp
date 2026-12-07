/// @file
/// @brief 为 ROS 仿真接入带噪位姿、轨迹预测和评测日志。

#include <algorithm>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <random>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include "core/diagnostics.hpp"
#include "predictor/factory.hpp"
#include "predictor/gaussian_predictor.hpp"

/// @brief 将仿真观测送入预测器，待真值到达后计算预测误差。
class PredictionNode : public rclcpp::Node
{
 public:
  PredictionNode() : Node("predictor_node")
  {
    predictor::DynamicsSettings dynamics;
    dynamics.position_std = declare_parameter("position_noise_std", 0.15);
    dynamics.attitude_std = declare_parameter("attitude_noise_std", 0.05);
    velocity_noise_std_ = declare_parameter("velocity_noise_std", 0.1);
    position_noise_std_ = dynamics.position_std;
    attitude_noise_std_ = dynamics.attitude_std;
    dynamics.thrust_diffusion = declare_parameter("dynamics_thrust_diffusion", .5);
    dynamics.angular_input_diffusion = declare_parameter("dynamics_angular_input_diffusion", .15);
    dynamics.warmup = declare_parameter("dynamics_warmup", .5);
    dynamics.hold_rotational_input = declare_parameter("dynamics_hold_rotational_input", false);
    dynamics.derivative_window = declare_parameter("dynamics_derivative_window", 0.);
    dynamics.thrust_derivative_weight = declare_parameter("dynamics_thrust_derivative_weight", .25);
    dynamics.rotational_derivative_weight = declare_parameter("dynamics_rotational_derivative_weight", .25);
    dynamics.derivative_jerk_penalty = declare_parameter("dynamics_derivative_jerk_penalty", .001);
    dynamics.thrust_decay_time = declare_parameter("dynamics_thrust_decay_time", 0.);
    dynamics.rotational_input_decay_time = declare_parameter("dynamics_rotational_input_decay_time", 0.);
    const auto inertia = declare_parameter<std::vector<double>>("dynamics_inertia_ratio", std::vector<double>{});
    if (!inertia.empty())
    {
      if (inertia.size() != 3) throw std::invalid_argument("dynamics_inertia_ratio requires three values");
      dynamics.inertia_ratio = Eigen::Vector3d(inertia[0], inertia[1], inertia[2]);
    }
    use_attitude_ = declare_parameter("use_attitude", true);
    const auto algorithm = declare_parameter<std::string>("prediction_algorithm", "pose_kf");
    predictor::PoseKFSettings pose_settings;
    pose_settings.process_variance     = declare_parameter("pose_kf_process_variance", 0.01);
    pose_settings.measurement_variance = declare_parameter("pose_kf_measurement_variance", 0.1);
    pose_settings.gravity              = declare_parameter("pose_kf_gravity", 9.81);
    pose_settings.world_up_sign        = declare_parameter("pose_kf_world_up_sign", 1.0);
    dynamics.gravity = pose_settings.gravity;
    predictor::LearningSettings learning;
    learning.checkpoint = declare_parameter<std::string>("model_file", "");

    noise_ = declare_parameter("inject_noise", true);
    rng_.seed(declare_parameter("noise_seed", 42));

    step_    = declare_parameter("prediction_step", 0.05);
    count_   = declare_parameter("prediction_steps", 20);
    max_gap_ = declare_parameter("max_time_gap", 1.0);
    if (!std::isfinite(step_) || step_ <= 0 || count_ <= 0 || count_ > 10000 ||
        !std::isfinite(max_gap_) || max_gap_ <= 0)
    {
      throw std::invalid_argument("invalid prediction step/count or max_time_gap");
    }

    learning.step = step_;
    learning.count = count_;
    filter_ = predictor::makePredictor(algorithm, use_attitude_, pose_settings, dynamics, learning);

    auto dir = std::filesystem::path(declare_parameter<std::string>("output_dir", "outputs/demo"));
    std::filesystem::create_directories(dir);
    auto sample_path =
        std::filesystem::path(declare_parameter<std::string>("samples_file", "samples.csv"));
    auto prediction_path = std::filesystem::path(
        declare_parameter<std::string>("predictions_file", "predictions.csv"));
    if (sample_path.is_relative())
    {
      sample_path = dir / sample_path;
    }
    if (prediction_path.is_relative())
    {
      prediction_path = dir / prediction_path;
    }
    if (!sample_path.parent_path().empty())
    {
      std::filesystem::create_directories(sample_path.parent_path());
    }
    if (!prediction_path.parent_path().empty())
    {
      std::filesystem::create_directories(prediction_path.parent_path());
    }

    samples_.open(sample_path);
    predictions_.open(prediction_path);
    if (!samples_ || !predictions_)
    {
      throw std::runtime_error("cannot open output CSV files");
    }

    samples_ << std::setprecision(12);
    predictions_ << std::setprecision(12);
    samples_ << "t,truth_x,truth_y,truth_z,measurement_x,measurement_y,measurement_"
                "z,estimate_x,estimate_y,estimate_z,std_x,std_y,std_z,"
                "position_error,horizon_error,velocity_error,position_nees";
    samples_ << ",truth_vx,truth_vy,truth_vz,measurement_vx,measurement_vy,measurement_vz,"
                "estimate_vx,estimate_vy,estimate_vz,measurement_qw,measurement_qx,measurement_qy,"
                "measurement_qz\n";
    predictions_ << "origin_t,target_t,pred_x,pred_y,pred_z,truth_x,truth_y,"
                    "truth_z,error,std_x,std_y,std_z\n";

    estimate_pub_ = create_publisher<nav_msgs::msg::Odometry>("estimate", 10);
    path_pub_     = create_publisher<nav_msgs::msg::Path>("prediction", 10);
    covariance_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("prediction_covariance", 10);
    if (algorithm == "dynamics_intent")
      inputs_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("prediction_dynamics_inputs", 10);
    measurement_pub_ = create_publisher<nav_msgs::msg::Odometry>("measurement_position", 50);
    pose_measurement_pub_ = create_publisher<nav_msgs::msg::Odometry>("measurement_pose", 50);
    metrics_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("metrics", 10);
    done_        = create_subscription<std_msgs::msg::Bool>("simulation_done",
                                                     rclcpp::QoS(1).transient_local(),
                                                     [this](const std_msgs::msg::Bool &message)
                                                     {
                                                       if (message.data)
                                                       {
                                                         finished_ = true;
                                                         samples_.flush();
                                                         predictions_.flush();
                                                       }
                                                     });
    sub_         = create_subscription<nav_msgs::msg::Odometry>(
        "odometry", rclcpp::QoS(50),
        [this](nav_msgs::msg::Odometry::ConstSharedPtr m) { receive(*m); });
  }

 private:
  /// @brief 缓存预测终点及其不确定性，直到真值覆盖目标时刻。
  struct Pending
  {
    double          origin, target;
    Eigen::Vector3d p, std;
  };

  /**
   * @brief 处理一帧仿真数据，发布预测并评估已到期的预测终点。
   * @param[in] m 仿真世界坐标系下的真值里程计消息。
   */
  void receive(const nav_msgs::msg::Odometry &m)
  {
    if (finished_)
    {
      return;
    }

    const double stamp = rclcpp::Time(m.header.stamp).seconds();
    if (!std::isfinite(stamp))
    {
      return;
    }

    Eigen::Matrix<double, 6, 1> truth;  // 从里程计读取的位置和速度真值。
    truth << m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z,
        m.twist.twist.linear.x, m.twist.twist.linear.y, m.twist.twist.linear.z;
    if (!truth.allFinite())
    {
      RCLCPP_WARN(get_logger(), "Skipping nonfinite odometry");
      return;
    }

    if (start_stamp_ < 0)
    {
      start_stamp_ = stamp;
    }
    // 预测器使用原始 ROS 时间戳。CSV 评测以首帧为零时刻。
    double t = stamp - start_stamp_, dt = last_stamp_ < 0 ? 0.01 : stamp - last_stamp_;
    if (dt <= 0)
    {
      RCLCPP_WARN(get_logger(), "Skipping duplicate/out-of-order stamp");
      return;
    }
    if (dt > max_gap_)
    {
      // 重新开始观测序列，丢弃需要跨越这段时间缺口才能评分的预测。
      filter_->reset();
      pending_.clear();
      RCLCPP_WARN(get_logger(), "Reset predictor after time gap %.3f", dt);
    }

    Eigen::Matrix<double, 6, 1> z = truth;
    if (noise_)
    {
      for (int i = 0; i < 6; ++i)
      {
        z(i) += normal_(rng_) * (i < 3 ? position_noise_std_ : velocity_noise_std_);
      }
    }

    Eigen::Quaterniond             orientation(m.pose.pose.orientation.w, m.pose.pose.orientation.x,
                                               m.pose.pose.orientation.y, m.pose.pose.orientation.z);
    if ((use_attitude_ && (!orientation.coeffs().allFinite() ||
                           !std::isfinite(orientation.norm()) || orientation.norm() < 1e-12)))
    {
      RCLCPP_WARN(get_logger(), "Skipping invalid attitude/angular velocity");
      return;
    }
    if (use_attitude_)
    {
      orientation.normalize();
      if (noise_)
      {
        Eigen::Vector3d rotation_noise;
        for (int k = 0; k < 3; ++k)
        {
          rotation_noise(k) = normal_(rng_) * attitude_noise_std_;
        }
        if (rotation_noise.norm() > 0)
        {
          // 在四元数右侧乘上随机旋转，使姿态噪声作用在机体坐标系中。
          orientation = orientation * Eigen::Quaterniond(predictor::rotationExp(rotation_noise));
        }
      }
    }
    predictor::Observation observation;
    observation.timestamp = stamp;
    observation.position  = z.head<3>();
    if (use_attitude_)
    {
      observation.orientation      = orientation;
    }
    filter_->update(observation);

    // 位置话题供仅使用位置的学习模型读取。
    // 发布的位置与送入预测器的带噪位置完全相同。
    nav_msgs::msg::Odometry measurement;
    measurement.header = m.header;
    measurement.pose.pose.position.x = observation.position.x();
    measurement.pose.pose.position.y = observation.position.y();
    measurement.pose.pose.position.z = observation.position.z();
    measurement.pose.pose.orientation.w = 1.0;
    measurement_pub_->publish(measurement);
    // 位姿话题复用送入预测器的带噪位置与姿态。
    // 里程计消息中的速度字段沿用默认值。
    if (observation.orientation)
    {
      measurement.pose.pose.orientation.w = observation.orientation->w();
      measurement.pose.pose.orientation.x = observation.orientation->x();
      measurement.pose.pose.orientation.y = observation.orientation->y();
      measurement.pose.pose.orientation.z = observation.orientation->z();
      pose_measurement_pub_->publish(measurement);
    }

    // 对每个待评分终点，在它自己的目标时间上插值得到位置真值。
    double horizon_error = std::numeric_limits<double>::quiet_NaN();
    while (!pending_.empty() && pending_.front().target <= t)
    {
      auto p = pending_.front();
      pending_.pop_front();
      if (last_stamp_ < 0 || p.target < last_stamp_ - start_stamp_)
      {
        continue;
      }
      double          a      = (p.target - (last_stamp_ - start_stamp_)) / dt;
      Eigen::Vector3d target = (1 - a) * last_truth_ + a * truth.head<3>();
      horizon_error          = (p.p - target).norm();
      predictions_ << p.origin << ',' << p.target;
      for (double v : p.p)
      {
        predictions_ << ',' << v;
      }
      for (double v : target)
      {
        predictions_ << ',' << v;
      }
      predictions_ << ',' << horizon_error;
      for (double v : p.std)
      {
        predictions_ << ',' << v;
      }
      predictions_ << '\n';
    }

    // 历史预热期间或神经网络的采样间隔内，当前帧可能没有预测结果。
    const bool ready = filter_->ready();
    predictor::PositionTrajectory future;
    std::vector<predictor::GaussianPose> gaussian;
    std::vector<predictor::DynamicsState> dynamics_states;
    if (ready)
    {
      // 复用同一组高斯过程预测，生成位置路径、姿态和协方差消息。
      if (const auto *gp = dynamic_cast<const predictor::GaussianPredictor *>(filter_.get()))
      {
        gaussian = gp->predictPoses(step_, count_);
        for (const auto &point : gaussian) future.push_back(point.position);
      }
      else if (const auto *dynamics = dynamic_cast<const predictor::DynamicsPredictor *>(filter_.get());
               dynamics && inputs_pub_)
      {
        dynamics_states = dynamics->predictStates(step_, count_);
        for (const auto &state : dynamics_states) future.push_back(state.position);
      }
      else
        future = filter_->predict(step_, count_);
    }
    if (ready && (future.size() != static_cast<size_t>(count_) ||
        !std::all_of(future.begin(), future.end(), [](const auto &p) { return p.allFinite(); })))
    {
      throw std::runtime_error(
          "Predictor must return exactly prediction_steps finite XYZ positions");
    }
    predictor::Diagnostics diagnostic;
    if (const auto *provider = dynamic_cast<const predictor::DiagnosticsProvider *>(filter_.get()))
    {
      diagnostic = provider->diagnostics();
    }
    Eigen::Vector3d forecast_std = Eigen::Vector3d::Constant(predictor::Diagnostics::unavailable);
    if (diagnostic.forecast_endpoint_covariance)
    {
      forecast_std = diagnostic.forecast_endpoint_covariance->diagonal().cwiseMax(0).cwiseSqrt();
    }
    if (!gaussian.empty())
      forecast_std = gaussian.back().covariance.diagonal().head<3>().cwiseMax(0).cwiseSqrt();
    if (ready) pending_.push_back({t, t + step_ * count_, future.back(), forecast_std});

    // 支持诊断的预测器通过可选接口提供当前估计状态。
    if (diagnostic.position.allFinite())
    {
      nav_msgs::msg::Odometry odom;
      odom.header               = m.header;
      odom.child_frame_id       = "prediction";
      odom.pose.pose.position.x = diagnostic.position.x();
      odom.pose.pose.position.y = diagnostic.position.y();
      odom.pose.pose.position.z = diagnostic.position.z();
      const auto q              = diagnostic.orientation.value_or(Eigen::Quaterniond::Identity());
      odom.pose.pose.orientation.w = q.w();
      odom.pose.pose.orientation.x = q.x();
      odom.pose.pose.orientation.y = q.y();
      odom.pose.pose.orientation.z = q.z();
      odom.twist.twist.linear.x    = diagnostic.velocity.x();
      odom.twist.twist.linear.y    = diagnostic.velocity.y();
      odom.twist.twist.linear.z    = diagnostic.velocity.z();
      odom.twist.twist.angular.x   = diagnostic.angular_velocity.x();
      odom.twist.twist.angular.y   = diagnostic.angular_velocity.y();
      odom.twist.twist.angular.z   = diagnostic.angular_velocity.z();
      for (int i = 0; i < 6; ++i)
      {
        for (int j = 0; j < 6; ++j)
        {
          odom.pose.covariance[6 * i + j]  = diagnostic.pose_covariance
                                                 ? (*diagnostic.pose_covariance)(i, j)
                                                 : predictor::Diagnostics::unavailable;
          odom.twist.covariance[6 * i + j] = diagnostic.twist_covariance
                                                 ? (*diagnostic.twist_covariance)(i, j)
                                                 : predictor::Diagnostics::unavailable;
        }
      }
      estimate_pub_->publish(odom);
    }

    nav_msgs::msg::Path path;
    path.header = m.header;
    for (size_t i = 0; i < future.size(); ++i)
    {
      geometry_msgs::msg::PoseStamped p;
      p.header = m.header;
      // Path 头部使用预测起点时间，各 PoseStamped 使用各自的未来时间。
      p.header.stamp =
          rclcpp::Time(m.header.stamp) + rclcpp::Duration::from_seconds((i + 1) * step_);
      p.pose.position.x = future[i].x();
      p.pose.position.y = future[i].y();
      p.pose.position.z = future[i].z();
      Eigen::Quaterniond rotation = Eigen::Quaterniond::Identity();
      if (!gaussian.empty()) rotation = gaussian[i].orientation;
      if (!dynamics_states.empty()) rotation = Eigen::Quaterniond(dynamics_states[i].rotation);
      p.pose.orientation.w = rotation.w();
      p.pose.orientation.x = rotation.x();
      p.pose.orientation.y = rotation.y();
      p.pose.orientation.z = rotation.z();
      path.poses.push_back(p);
    }
    if (ready) path_pub_->publish(path);
    if (!dynamics_states.empty())
    {
      std_msgs::msg::Float64MultiArray inputs;
      inputs.layout.dim.resize(2);
      inputs.layout.dim[0].label = "forecast_point";
      inputs.layout.dim[0].size = dynamics_states.size();
      inputs.layout.dim[0].stride = dynamics_states.size() * 5;
      inputs.layout.dim[1].label = "time_thrust_body_ux_uy_uz";
      inputs.layout.dim[1].size = inputs.layout.dim[1].stride = 5;
      inputs.data.reserve(dynamics_states.size() * 5);
      for (std::size_t i = 0; i < dynamics_states.size(); ++i)
      {
        const auto &state = dynamics_states[i];
        inputs.data.push_back(stamp + (i + 1) * step_);
        inputs.data.push_back(state.specific_thrust);
        for (double value : state.rotational_input) inputs.data.push_back(value);
      }
      inputs_pub_->publish(inputs);
    }
    if (!gaussian.empty())
    {
      std_msgs::msg::Float64MultiArray covariance;
      // 每个预测点包含目标 ROS 时间及按行排列的 6×6 位姿协方差。
      covariance.layout.dim.resize(2);
      covariance.layout.dim[0].label = "forecast_point";
      covariance.layout.dim[0].size = gaussian.size();
      covariance.layout.dim[0].stride = gaussian.size() * 37;
      covariance.layout.dim[1].label = "time_and_covariance";
      covariance.layout.dim[1].size = covariance.layout.dim[1].stride = 37;
      for (std::size_t i = 0; i < gaussian.size(); ++i)
      {
        covariance.data.push_back(stamp + (i + 1) * step_);
        for (int row = 0; row < 6; ++row)
          for (int column = 0; column < 6; ++column)
            covariance.data.push_back(gaussian[i].covariance(row, column));
      }
      covariance_pub_->publish(covariance);
    }

    const Eigen::Vector3d error  = diagnostic.position - truth.head<3>();
    Eigen::Vector3d position_std = Eigen::Vector3d::Constant(predictor::Diagnostics::unavailable);
    double          nees         = predictor::Diagnostics::unavailable;
    if (diagnostic.pose_covariance)
    {
      const Eigen::Matrix3d covariance = diagnostic.pose_covariance->topLeftCorner<3, 3>();
      position_std                     = covariance.diagonal().cwiseMax(0).cwiseSqrt();
      // 用位置协方差对估计残差加权，得到归一化估计误差平方（NEES）。
      nees                             = error.dot(covariance.ldlt().solve(error));
    }

    // 指标字段的顺序须同时匹配样本 CSV 表头和查看器使用的下标。
    std_msgs::msg::Float64MultiArray metrics;
    metrics.data.push_back(t);
    for (double v : truth.head<3>())
    {
      metrics.data.push_back(v);
    }
    for (double v : z.head<3>())
    {
      metrics.data.push_back(v);
    }
    for (double v : diagnostic.position)
    {
      metrics.data.push_back(v);
    }
    for (double v : position_std)
    {
      metrics.data.push_back(v);
    }
    metrics.data.push_back(error.norm());
    metrics.data.push_back(horizon_error);
    metrics.data.push_back((diagnostic.velocity - truth.tail<3>()).norm());
    metrics.data.push_back(nees);
    metrics_pub_->publish(metrics);

    for (size_t i = 0; i < metrics.data.size(); ++i)
    {
      if (i)
      {
        samples_ << ',';
      }
      samples_ << metrics.data[i];
    }
    for (double v : truth.tail<3>()) samples_ << ',' << v;
    for (double v : z.tail<3>()) samples_ << ',' << v;
    for (double v : diagnostic.velocity) samples_ << ',' << v;
    if (observation.orientation)
      samples_ << ',' << orientation.w() << ',' << orientation.x() << ',' << orientation.y() << ','
               << orientation.z();
    else
      samples_ << ",nan,nan,nan,nan";
    samples_ << '\n';
    if (++received_ % 100 == 0)
    {
      samples_.flush();
      predictions_.flush();
    }

    last_truth_ = truth.head<3>();
    last_stamp_ = stamp;
  }

  double position_noise_std_, velocity_noise_std_, attitude_noise_std_;
  std::unique_ptr<predictor::Predictor>                filter_;
  bool                                                 noise_;
  bool                                                 use_attitude_;
  bool                                                 finished_ = false;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr done_;
  std::mt19937                                         rng_;
  std::normal_distribution<double>                     normal_;
  double              step_, max_gap_, start_stamp_ = -1, last_stamp_ = -1;
  int                 count_, received_ = 0;
  Eigen::Vector3d     last_truth_ = Eigen::Vector3d::Zero();
  std::deque<Pending> pending_;
  std::ofstream       samples_, predictions_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr       sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr          estimate_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr          measurement_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr          pose_measurement_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr              path_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr metrics_pub_, covariance_pub_, inputs_pub_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  try
  {
    rclcpp::spin(std::make_shared<PredictionNode>());
  }
  catch (const std::exception &e)
  {
    RCLCPP_ERROR(rclcpp::get_logger("predictor"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  if (rclcpp::ok())
  {
    rclcpp::shutdown();
  }
  return 0;
}

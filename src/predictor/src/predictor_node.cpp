/// @file
/// @brief ROS adapter for noisy pose observations, future paths and benchmark logging.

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

/// @brief Feed simulated observations to a predictor and score forecasts against delayed truth.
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
  /// @brief Endpoint and uncertainty retained until truth reaches the target time.
  struct Pending
  {
    double          origin, target;
    Eigen::Vector3d p, std;
  };

  /**
   * @brief Process one simulator sample, publish predictions and score eligible endpoints.
   * @param[in] m Ground-truth odometry in the simulation world frame.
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

    Eigen::Matrix<double, 6, 1> truth;  // ROS position/velocity observations, not algorithm state.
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
    // The predictor uses the ROS timestamp. CSV scoring uses time relative to the first sample.
    double t = stamp - start_stamp_, dt = last_stamp_ < 0 ? 0.01 : stamp - last_stamp_;
    if (dt <= 0)
    {
      RCLCPP_WARN(get_logger(), "Skipping duplicate/out-of-order stamp");
      return;
    }
    if (dt > max_gap_)
    {
      // Break the sequence and discard endpoints that would be scored across the gap.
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
        const double angle = rotation_noise.norm();
        if (angle > 0)
        {
          // Right multiplication applies the sampled rotation noise in body coordinates.
          orientation =
              orientation * Eigen::Quaterniond(Eigen::AngleAxisd(angle, rotation_noise / angle));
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

    // Position-only observation for learned predictors, identical to the noisy
    // input used above. Do not expose simulator truth or onboard velocity.
    nav_msgs::msg::Odometry measurement;
    measurement.header = m.header;
    measurement.pose.pose.position.x = observation.position.x();
    measurement.pose.pose.position.y = observation.position.y();
    measurement.pose.pose.position.z = observation.position.z();
    measurement.pose.pose.orientation.w = 1.0;
    measurement_pub_->publish(measurement);
    // Independent pose-only topic: reuse exactly the noisy observation above.
    // Never publish simulator velocity, acceleration or truth on this interface.
    if (observation.orientation)
    {
      measurement.pose.pose.orientation.w = observation.orientation->w();
      measurement.pose.pose.orientation.x = observation.orientation->x();
      measurement.pose.pose.orientation.y = observation.orientation->y();
      measurement.pose.pose.orientation.z = observation.orientation->z();
      pose_measurement_pub_->publish(measurement);
    }

    // Score each queued endpoint against truth interpolated at its own target timestamp.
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

    // Warm-up and the neural sampling grid can leave an odometry message without a forecast.
    const bool ready = filter_->ready();
    predictor::PositionTrajectory future;
    std::vector<predictor::GaussianPose> gaussian;
    if (ready)
    {
      // Use the GP pose result once for both the position path and its attitude/covariance payload.
      if (const auto *gp = dynamic_cast<const predictor::GaussianPredictor *>(filter_.get()))
      {
        gaussian = gp->predictPoses(step_, count_);
        for (const auto &point : gaussian) future.push_back(point.position);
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

    // Estimated state is optional diagnostics, independent of the position-only prediction output.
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
      // The Path header marks the forecast origin; each PoseStamped marks its future sample time.
      p.header.stamp =
          rclcpp::Time(m.header.stamp) + rclcpp::Duration::from_seconds((i + 1) * step_);
      p.pose.position.x = future[i].x();
      p.pose.position.y = future[i].y();
      p.pose.position.z = future[i].z();
      const Eigen::Quaterniond rotation = gaussian.empty() ? Eigen::Quaterniond::Identity()
                                                          : gaussian[i].orientation;
      p.pose.orientation.w = rotation.w();
      p.pose.orientation.x = rotation.x();
      p.pose.orientation.y = rotation.y();
      p.pose.orientation.z = rotation.z();
      path.poses.push_back(p);
    }
    if (ready) path_pub_->publish(path);
    if (!gaussian.empty())
    {
      std_msgs::msg::Float64MultiArray covariance;
      // [target ROS time, row-major 6x6 pose covariance] for every path point.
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
      // Normalized estimation error squared uses the position covariance to weight the residual.
      nees                             = error.dot(covariance.ldlt().solve(error));
    }

    // Keep this prefix in the same order as the samples CSV and the viewer's metrics indices.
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
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr metrics_pub_, covariance_pub_;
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

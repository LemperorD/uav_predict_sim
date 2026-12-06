/// @file
/// @brief 仿真使用的世界坐标系解析参考轨迹。

#pragma once

#include <array>
#include <cmath>
#include <stdexcept>
#include <string>

namespace predictor
{

  /// @brief 依次为时间、世界系三维位置、速度和加速度，采用国际单位制。
  using TrajectorySample = std::array<double, 10>;
  using Vector3          = std::array<double, 3>;

  /// @brief 内置解析仿真轨迹的配置。
  struct TrajectorySettings
  {
    std::string type = "figure8";
    Vector3     origin{0, 0, 2};  ///< 轨迹起点或中心的世界坐标，单位为米。
    Vector3     velocity{1, 0.4, 0};  ///< 直线运动的初始速度，单位为米每秒。
    Vector3     acceleration{0.2, 0, 0};  ///< 匀加速轨迹的加速度，单位为米每二次方秒。
    Vector3     amplitude{4, 3, 0.6};  ///< 各轴振幅，单位为米。
    Vector3     frequency{0.35, 0.7, 0.5};  ///< 各轴角频率，单位为弧度每秒。
    Vector3     phase{0, 0, 0};             ///< 各轴初始相位，单位为弧度。
    double      radius         = 4;  ///< 圆形或螺旋轨迹的半径，单位为米。
    double      angular_speed  = 0.35;  ///< 圆形或螺旋轨迹的有符号角速度，单位为弧度每秒。
    double      circle_phase   = 0;  ///< 圆形或螺旋轨迹的初始相位，单位为弧度。
    double      vertical_speed = 0.2;  ///< 螺旋轨迹的竖直速度，单位为米每秒。

    /**
     * @brief 采样前检查轨迹类型和数值参数。
     * @throws std::invalid_argument 轨迹类型未知、存在非有限值或半径不为正时抛出。
     */
    void validate() const
    {
      if (type != "hover" && type != "straight" && type != "acceleration" && type != "circle" &&
          type != "helix" && type != "figure8" && type != "sinusoid")
      {
        throw std::invalid_argument(
            "trajectory must be hover, straight, acceleration, "
            "circle, helix, figure8 or sinusoid");
      }

      for (const auto& values : {origin, velocity, acceleration, amplitude, frequency, phase})
      {
        for (double value : values)
        {
          if (!std::isfinite(value))
          {
            throw std::invalid_argument("trajectory vectors must be finite");
          }
        }
      }

      if (!std::isfinite(radius) || radius <= 0 || !std::isfinite(angular_speed) ||
          !std::isfinite(circle_phase) || !std::isfinite(vertical_speed))
      {
        throw std::invalid_argument(
            "radius must be positive; circle/helix parameters must be finite");
      }
    }
  };

  /**
   * @brief 计算内置轨迹及其一阶、二阶解析导数。
   * @param[in] s 已通过 TrajectorySettings::validate() 检查的轨迹参数。
   * @param[in] t 自仿真开始起经过的时间，单位为秒。
   * @return 一个 TrajectorySample，依次包含时间、位置、速度和加速度。
   */
  inline TrajectorySample SampleTrajectory(const TrajectorySettings& s, double t)
  {
    TrajectorySample r{t, s.origin[0], s.origin[1], s.origin[2], 0, 0, 0, 0, 0, 0};

    if (s.type == "straight" || s.type == "acceleration")
    {
      for (int i = 0; i < 3; ++i)
      {
        double a = s.type == "acceleration" ? s.acceleration[i] : 0;
        r[1 + i] += s.velocity[i] * t + 0.5 * a * t * t;
        r[4 + i] = s.velocity[i] + a * t;
        r[7 + i] = a;
      }
    }
    else if (s.type == "circle" || s.type == "helix")
    {
      double angle = s.angular_speed * t + s.circle_phase;
      double x     = s.radius * std::cos(angle);
      double y     = s.radius * std::sin(angle);

      r[1] += x;
      r[2] += y;
      r[4] = -s.angular_speed * y;
      r[5] = s.angular_speed * x;
      r[7] = -s.angular_speed * s.angular_speed * x;
      r[8] = -s.angular_speed * s.angular_speed * y;

      if (s.type == "helix")
      {
        r[3] += s.vertical_speed * t;
        r[6] = s.vertical_speed;
      }
    }
    else if (s.type == "figure8" || s.type == "sinusoid")
    {
      for (int i = 0; i < 3; ++i)
      {
        // 八字轨迹令 Y 方向频率为 X 方向的两倍，Z 方向仍使用独立频率。
        double w     = s.type == "figure8" && i == 1 ? 2 * s.frequency[0] : s.frequency[i];
        double angle = w * t + s.phase[i];
        r[1 + i] += s.amplitude[i] * std::sin(angle);
        r[4 + i] = s.amplitude[i] * w * std::cos(angle);
        r[7 + i] = -s.amplitude[i] * w * w * std::sin(angle);
      }
    }

    return r;
  }

}  // namespace predictor

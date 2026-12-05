/// @file
/// @brief Plot profiles for the predictor node's metrics message.

#pragma once

#include <stdexcept>
#include <string>
#include <vector>

/// @brief A single diagnostic series selected from the ROS metrics array.
struct DiagnosticCurve
{
  std::string label;
  size_t      metric_index;  ///< Zero-based field index in the metrics payload.
  bool        square = false;  ///< Convert a standard deviation to a variance before plotting.
};
/// @brief Curves that share a subplot and vertical scale.
struct DiagnosticPanel
{
  std::string                  title;
  double                       maximum;
  std::vector<DiagnosticCurve> curves;
};

/// @brief Select which diagnostics the viewer plots for a predictor profile.
class PredictorVisualization
{
 public:
  virtual ~PredictorVisualization()                                      = default;
  /**
   * @brief Specify subplot titles, curves and vertical limits.
   * @param[in] error_max Upper limit for position and horizon errors in metres.
   * @param[in] covariance_max Upper limit for position variance in m².
   * @param[in] velocity_max Upper limit for velocity error in m/s.
   * @return Panels in display order.
   */
  virtual std::vector<DiagnosticPanel> panels(double error_max, double covariance_max,
                                              double velocity_max) const = 0;

 protected:
  std::vector<DiagnosticPanel> common(double error_max, double covariance_max) const
  {
    return {{"Position and forecast error",
             error_max,
             {{"position error (m)", 13}, {"horizon error (m)", 14}}},
            {"Position covariance",
             covariance_max,
             {{"Pxx (m2)", 10, true}, {"Pyy (m2)", 11, true}, {"Pzz (m2)", 12, true}}}};
  }
};
/// @brief Profile with forecast and position errors, position covariance and velocity error.
class PoseKFVisualization final : public PredictorVisualization
{
 public:
  std::vector<DiagnosticPanel> panels(double e, double c, double v) const override
  {
    auto result = common(e, c);
    result.push_back({"Velocity estimation error", v, {{"velocity error (m/s)", 15}}});
    return result;
  }
};

/// @brief Profile for predictors displayed using the forecast error alone.
class ForecastVisualization final : public PredictorVisualization
{
 public:
  std::vector<DiagnosticPanel> panels(double e, double, double) const override
  {
    return {{"Forecast error (after warmup)", e, {{"horizon error (m)", 14}}}};
  }
};

#pragma once

#include <stdexcept>
#include <string>
#include <vector>

struct DiagnosticCurve
{
  std::string label;
  size_t      metric_index;
  bool        square = false;
};
struct DiagnosticPanel
{
  std::string                  title;
  double                       maximum;
  std::vector<DiagnosticCurve> curves;
};

// A visualization backend declares panels without owning the 3-D scene or ROS
// subscriptions. New predictors extend this interface and register in the factory.
class PredictorVisualization
{
 public:
  virtual ~PredictorVisualization()                                      = default;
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

// Learned forecasters supply XYZ only; do not invent covariance/state panels.
class ForecastVisualization final : public PredictorVisualization
{
 public:
  std::vector<DiagnosticPanel> panels(double e, double, double) const override
  {
    return {{"Forecast error (after warmup)", e, {{"horizon error (m)", 14}}}};
  }
};

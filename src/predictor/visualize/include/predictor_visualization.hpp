/// @file
/// @brief 根据预测节点的指标消息选择用于展示的曲线。

#pragma once

#include <stdexcept>
#include <string>
#include <vector>

/// @brief 从 ROS 指标数组中选取的单条诊断曲线。
struct DiagnosticCurve
{
  std::string label;
  size_t      metric_index;  ///< 字段在指标数组中的下标，从零开始。
  bool        square = false;  ///< 绘图前是否将标准差平方得到方差。
};
/// @brief 共用一个子图和纵轴刻度的曲线。
struct DiagnosticPanel
{
  std::string                  title;
  double                       maximum;
  std::vector<DiagnosticCurve> curves;
};

/// @brief 为各预测器的显示配置选择要绘制的诊断量。
class PredictorVisualization
{
 public:
  virtual ~PredictorVisualization()                                      = default;
  /**
   * @brief 指定各子图标题、曲线和纵轴上限。
   * @param[in] error_max 当前位置误差及预测误差的纵轴上限，单位为米。
   * @param[in] covariance_max 位置方差的纵轴上限，单位为平方米。
   * @param[in] velocity_max 速度误差的纵轴上限，单位为米每秒。
   * @return 按显示顺序排列的各子图。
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
/// @brief 绘制预测误差、位置误差、位置方差及速度误差。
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

/// @brief 用于只绘制预测误差的显示配置。
class ForecastVisualization final : public PredictorVisualization
{
 public:
  std::vector<DiagnosticPanel> panels(double e, double, double) const override
  {
    return {{"Forecast error (after warmup)", e, {{"horizon error (m)", 14}}}};
  }
};

#include <stdexcept>
#include "predictor_visualization.hpp"
int main()
{
  ForecastVisualization learned;
  const auto learned_panels = learned.panels(2, 3, 4);
  if (learned_panels.size() != 1 || learned_panels[0].curves.size() != 1 ||
      learned_panels[0].curves[0].metric_index != 14)
    throw std::runtime_error("Learned forecasts must display horizon error without fabricated diagnostics");
  PoseKFVisualization pose;
  const auto          p = pose.panels(2, 3, 4);
  if (p[2].curves.size() != 1 || p[2].curves[0].metric_index != 15 || p[2].maximum != 4 ||
      !p[1].curves[0].square || p[1].curves[0].metric_index != 10)
    throw std::runtime_error("Pose-KF must show velocity error and square standard deviations");
}

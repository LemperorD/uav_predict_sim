/// @file
/// @brief 在无图形界面环境中绘制并比较仿真样本 CSV。

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "matplotlibcpp.h"
namespace plt = matplotlibcpp;

/// @brief 一组按 CSV 列名索引的仿真数据，缺失诊断量用 NaN 表示。
struct Run
{
  std::string                                label;
  std::vector<std::string>                   names;
  std::map<std::string, std::vector<double>> columns;
  /**
   * @brief 读取并校验一次仿真运行的时间序列。
   * @param[in] path 预测节点写出的样本 CSV 路径。
   * @param[in] name 图例中这一组数据的名称。
   */
  Run(const std::string &path, std::string name) : label(std::move(name))
  {
    std::ifstream in(path);
    if (!in) throw std::runtime_error("cannot open samples CSV: " + path);
    std::string line, cell;
    std::getline(in, line);
    std::stringstream header(line);
    while (std::getline(header, cell, ','))
    {
      if (!cell.empty() && cell.back() == '\r') cell.pop_back();
      if (columns.count(cell)) throw std::runtime_error("duplicate CSV column: " + cell);
      names.push_back(cell);
      columns[cell] = {};
    }
    while (std::getline(in, line))
    {
      std::stringstream row(line);
      for (const auto &column : names)
      {
        if (!std::getline(row, cell, ','))
          throw std::runtime_error("invalid sample row in " + path);
        size_t       end   = 0;
        const double value = std::stod(cell, &end);
        // 缺失诊断值保留 NaN，同时拒绝无穷大。
        if (std::isinf(value)) throw std::runtime_error("infinite CSV value");
        if (end != cell.size() && cell.substr(end) != "\r")
          throw std::runtime_error("invalid numeric CSV cell");
        columns[column].push_back(value);
      }
      if (std::getline(row, cell, ',')) throw std::runtime_error("extra sample columns");
    }
    if (get("t").empty()) throw std::runtime_error("no samples to plot");
    for (size_t i = 0; i < get("t").size(); ++i)
      if (!std::isfinite(get("t")[i]) || (i && get("t")[i] <= get("t")[i - 1]))
        throw std::runtime_error("CSV timestamps must be finite and strictly increasing");
    for (const auto &required :
         {"truth_x", "truth_y", "measurement_x", "measurement_y", "estimate_x", "estimate_y",
          "position_error", "horizon_error", "velocity_error", "std_x", "std_y", "std_z"})
      get(required);
  }
  /**
   * @param[in] name CSV 列名。
   * @return 指定列按时间戳排列的数据。
   * @throws std::runtime_error 找不到指定列时抛出。
   */
  const std::vector<double> &get(const std::string &name) const
  {
    const auto found = columns.find(name);
    if (found == columns.end()) throw std::runtime_error("missing CSV column: " + name);
    return found->second;
  }
};

int main(int argc, char **argv)
{
  try
  {
    if (argc < 3)
      throw std::runtime_error(
          "usage: prediction_plot samples.csv output.png [--profile cv|ca|pose_kf|dynamics|limm|gru|gpr|dynamics_gp] "
          "[--label name] [--baseline name samples.csv]...");
    std::string                                      profile = "pose_kf", label = "current";
    std::vector<std::pair<std::string, std::string>> baselines;
    for (int i = 3; i < argc; ++i)
    {
      const std::string option = argv[i];
      if ((option == "--profile" || option == "--label") && i + 1 < argc)
      {
        (option == "--profile" ? profile : label) = argv[++i];
      }
      else if (option == "--baseline" && i + 2 < argc)
      {
        const std::string name = argv[++i];
        baselines.emplace_back(name, argv[++i]);
      }
      else
        throw std::runtime_error("invalid plot option: " + option);
    }
    if (profile != "cv" && profile != "ca" && profile != "pose_kf" && profile != "dynamics" &&
        profile != "limm" && profile != "gru" && profile != "gpr" && profile != "dynamics_gp")
      throw std::runtime_error("unknown plot profile: " + profile);
    std::vector<Run> runs;
    runs.emplace_back(argv[1], label);
    for (const auto &baseline : baselines) runs.emplace_back(baseline.second, baseline.first);
    const auto &run = runs.front();
    const auto &t   = run.get("t");
    plt::backend("Agg");  // 使用非交互式后端，在无图形界面的机器上输出 PNG。
    plt::figure_size(1600, 1100);
    plt::subplot(2, 2, 1);
    plt::title("Trajectory (XY projection)");
    plt::named_plot("truth", run.get("truth_x"), run.get("truth_y"), "k--");
    plt::named_plot("observation", run.get("measurement_x"), run.get("measurement_y"), "k.");
    for (const auto &r : runs) plt::named_plot(r.label, r.get("estimate_x"), r.get("estimate_y"));
    plt::xlabel("x (m)");
    plt::ylabel("y (m)");
    plt::legend();
    plt::grid(true);
    plt::subplot(2, 2, 2);
    plt::title("Position and time-aligned horizon error");
    for (const auto &r : runs)
    {
      plt::named_plot(r.label + " position", r.get("t"), r.get("position_error"));
      // 待真值覆盖先前预测的终点后，才会生成对应的预测误差。
      std::vector<double> forecast_times, forecast_errors;
      for (size_t i = 0; i < r.get("t").size(); ++i)
        if (std::isfinite(r.get("horizon_error")[i]))
        {
          forecast_times.push_back(r.get("t")[i]);
          forecast_errors.push_back(r.get("horizon_error")[i]);
        }
      plt::named_plot(r.label + " horizon", forecast_times, forecast_errors, "--");
    }
    plt::xlabel("time (s)");
    plt::ylabel("error (m)");
    plt::legend();
    plt::grid(true);
    plt::subplot(2, 2, 3);
    plt::title(label + " position covariance diagonal");
    for (const auto &axis : {"x", "y", "z"})
    {
      auto variance = run.get(std::string("std_") + axis);
      for (auto &v : variance) v *= v;  // 将记录的标准差平方得到方差。
      plt::named_plot(std::string("P") + axis + axis, t, variance);
    }
    plt::xlabel("time (s)");
    plt::ylabel("variance (m^2)");
    plt::legend();
    plt::grid(true);
    plt::subplot(2, 2, 4);
    plt::title("Velocity estimation error");
    for (const auto &r : runs) plt::named_plot(r.label, r.get("t"), r.get("velocity_error"));
    plt::ylabel("error (m/s)");
    plt::legend();
    plt::xlabel("time (s)");
    plt::grid(true);
    plt::tight_layout();
    auto parent = std::filesystem::path(argv[2]).parent_path();
    if (!parent.empty()) std::filesystem::create_directories(parent);
    plt::save(argv[2]);
    plt::close();
  }
  catch (const std::exception &e)
  {
    if (Py_IsInitialized() && PyErr_Occurred()) PyErr_Print();
    std::cerr << e.what() << '\n';
    return 1;
  }
  return 0;
}

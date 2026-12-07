/// @file
/// @brief 复用 ROS 节点的预测器实现，逐窗口回放历史观测。
/// @details 二进制标准输入以两个 uint64_t 开头，依次为窗口数量和每个窗口的样本数。
///          随后是由 float64 组成的观测行，依次为世界坐标 XYZ 和按 WXYZ 排列的四元数。
///          二进制标准输出按预测时刻写入记录，字段由算法决定。

#include "predictor/factory.hpp"
#include "predictor/gaussian_predictor.hpp"

#include <array>
#include <cstdint>
#include <iostream>
#include <string_view>

namespace
{
  template<typename T>
  void read(T &value)
  {
    if (!std::cin.read(reinterpret_cast<char *>(&value), sizeof(value)))
      throw std::runtime_error("Incomplete replay request");
  }

  void write(double value)
  {
    std::cout.write(reinterpret_cast<const char *>(&value), sizeof(value));
  }

  void writeQuaternion(const Eigen::Quaterniond &q)
  {
    for (double value : {q.w(), q.x(), q.y(), q.z()}) write(value);
  }
}

int main(int argc, char **argv)
{
  try
  {
    const bool state_output = argc > 1 && std::string_view(argv[argc - 1]) == "--dynamics-state";
    if (state_output) --argc;
    if (argc != 6 && argc != 7 && argc != 13 && argc != 14)
      throw std::invalid_argument("replay METHOD INPUT_STEP OUTPUT_STEP COUNT HISTORY_SECONDS [MODEL] "
                                  "[--dynamics-propagation WINDOW WT WU JERK TAUC TAUU] [--dynamics-state]");
    std::ios::sync_with_stdio(false);
    std::cin.tie(nullptr);
    const bool omit_restoring_trend = std::string_view(argv[1]) == "dynamics_intent_no_trend";
    const std::string method = omit_restoring_trend ? "dynamics_intent" : argv[1];
    const double input_step = std::stod(argv[2]);
    const double step = std::stod(argv[3]);
    const int count = std::stoi(argv[4]);
    const double history_seconds = std::stod(argv[5]);
    if (!std::isfinite(input_step) || input_step <= 0 || !std::isfinite(step) || step <= 0 ||
        count <= 0 || count > 10000)
      throw std::invalid_argument("Invalid replay timing");
    constexpr std::string_view feature_suffix = "_features";
    const std::string_view name = method;
    const auto export_mode = name.size() > feature_suffix.size() &&
        name.substr(name.size() - feature_suffix.size()) == feature_suffix
        ? predictor::gaussianMode(name.substr(0, name.size() - feature_suffix.size())) : std::nullopt;
    predictor::DynamicsSettings dynamics;
    dynamics.warmup = history_seconds;
    dynamics.intent_restoring_trend = !omit_restoring_trend;
    predictor::LearningSettings learned;
    learned.step = step;
    learned.count = count;
    const bool has_model = argc == 7 || argc == 14;
    if (has_model) learned.checkpoint = argv[6];
    if (argc >= 13)
    {
      const int option = has_model ? 7 : 6;
      if (std::string(argv[option]) != "--dynamics-propagation")
        throw std::invalid_argument("Expected --dynamics-propagation after replay arguments");
      dynamics.derivative_window = std::stod(argv[option + 1]);
      dynamics.thrust_derivative_weight = std::stod(argv[option + 2]);
      dynamics.rotational_derivative_weight = std::stod(argv[option + 3]);
      dynamics.derivative_jerk_penalty = std::stod(argv[option + 4]);
      dynamics.thrust_decay_time = std::stod(argv[option + 5]);
      dynamics.rotational_input_decay_time = std::stod(argv[option + 6]);
    }
    std::uint64_t windows, length;
    read(windows);
    read(length);
    if (!windows || !length || length > 100000) throw std::invalid_argument("Invalid replay dimensions");

    // 训练可以直接导出高斯过程的输入特征，供模型拟合使用。
    predictor::GaussianFeatures features(export_mode.value_or(predictor::GaussianMode::pose), dynamics);
    auto model = export_mode ? nullptr : predictor::makePredictor(method, true, {}, dynamics, learned);
    const auto *dynamics_model = dynamic_cast<const predictor::DynamicsPredictor *>(model.get());
    if (state_output && !dynamics_model)
      throw std::invalid_argument("--dynamics-state requires dynamics or dynamics_intent");
    for (std::uint64_t window = 0; window < windows; ++window)
    {
      // 每个离线窗口都从零时刻和空历史开始处理。
      if (model) model->reset();
      else features.reset();
      for (std::uint64_t i = 0; i < length; ++i)
      {
        std::array<double, 7> row;
        read(row);
        predictor::Observation pose;
        pose.timestamp = i * input_step;
        pose.position = {row[0], row[1], row[2]};
        pose.orientation = Eigen::Quaterniond(row[3], row[4], row[5], row[6]);
        if (model) model->update(pose);
        else features.update(pose);
      }
      if (export_mode)
      {
        // 训练数据包含特征向量和参考位姿，后者用于计算位姿残差。
        for (const auto &point : features.future(step, count))
        {
          for (double value : point.input) write(value);
          if (*export_mode == predictor::GaussianMode::conditioned_intent) write(point.restoring_rate_squared);
          for (double value : point.reference_position) write(value);
          writeQuaternion(Eigen::Quaterniond(point.reference_rotation));
        }
      }
      else if (state_output)
      {
        for (const auto &state : dynamics_model->predictStates(step, count))
        {
          for (double value : state.position) write(value);
          writeQuaternion(Eigen::Quaterniond(state.rotation));
          write(state.specific_thrust);
          for (double value : state.rotational_input) write(value);
        }
      }
      else if (auto *gp = dynamic_cast<predictor::GaussianPredictor *>(model.get()))
      {
        for (const auto &pose : gp->predictPoses(step, count))
        {
          for (double value : pose.position) write(value);
          writeQuaternion(pose.orientation);
          // 按行写入 6×6 协方差，与 Python 读取端的布局一致。
          for (int i = 0; i < 6; ++i)
            for (int j = 0; j < 6; ++j) write(pose.covariance(i, j));
        }
      }
      else
      {
        if (!model->ready()) throw std::runtime_error("Model not ready at forecast origin");
        for (const auto &position : model->predict(step, count))
          for (double value : position) write(value);
      }
    }
    if (!std::cout) throw std::runtime_error("Could not write replay output");
  }
  catch (const std::exception &error)
  {
    std::cerr << error.what() << '\n';
    return 1;
  }
}

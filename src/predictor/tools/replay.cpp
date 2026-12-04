// Offline adapter for training/benchmarking. Runtime and replay construct the same predictors.
#include "predictor/factory.hpp"
#include "predictor/gaussian_predictor.hpp"

#include <array>
#include <cstdint>
#include <iostream>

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
    if (argc < 6 || argc > 7)
      throw std::invalid_argument("replay METHOD INPUT_STEP OUTPUT_STEP COUNT HISTORY_SECONDS [MODEL]");
    const std::string method = argv[1];
    const double input_step = std::stod(argv[2]);
    const double step = std::stod(argv[3]);
    const int count = std::stoi(argv[4]);
    const double history_seconds = std::stod(argv[5]);
    if (!std::isfinite(input_step) || input_step <= 0 || !std::isfinite(step) || step <= 0 ||
        count <= 0 || count > 10000)
      throw std::invalid_argument("Invalid replay timing");
    const bool exporting = method == "gpr_features" || method == "dynamics_gp_features";
    predictor::DynamicsSettings dynamics;
    dynamics.warmup = history_seconds;
    predictor::LearningSettings learned;
    learned.step = step;
    learned.count = count;
    if (argc == 7) learned.checkpoint = argv[6];
    std::uint64_t windows, length;
    read(windows);
    read(length);
    if (!windows || !length || length > 100000) throw std::invalid_argument("Invalid replay dimensions");

    predictor::GaussianFeatures features(method == "dynamics_gp_features", dynamics);
    auto model = exporting ? nullptr : predictor::makePredictor(method, true, {}, dynamics, learned);
    for (std::uint64_t window = 0; window < windows; ++window)
    {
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
      if (exporting)
      {
        for (const auto &point : features.future(step, count))
        {
          for (double value : point.input) write(value);
          for (double value : point.reference_position) write(value);
          writeQuaternion(Eigen::Quaterniond(point.reference_rotation));
        }
      }
      else if (auto *gp = dynamic_cast<predictor::GaussianPredictor *>(model.get()))
      {
        for (const auto &pose : gp->predictPoses(step, count))
        {
          for (double value : pose.position) write(value);
          writeQuaternion(pose.orientation);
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

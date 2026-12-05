/// @file
/// @brief Fixed-grid observation buffering and native TorchScript inference.

#include "predictor/learned_predictor.hpp"

#include <sstream>
#ifdef UAV_PREDICTOR_TORCH
#include <ATen/Parallel.h>
#include <torch/script.h>
#endif

namespace predictor
{
  struct LearnedPredictor::Model
  {
#ifdef UAV_PREDICTOR_TORCH
    torch::jit::Module module;
#endif
  };

  LearnedPredictor::LearnedPredictor(const std::string &algorithm, const LearningSettings &settings)
      : model_(std::make_unique<Model>()), settings_(settings)
  {
#ifdef UAV_PREDICTOR_TORCH
    validateHorizon(settings.step, settings.count);
    at::set_num_threads(1);
    // The archived metadata records the model identity and the fixed training grid.
    torch::jit::ExtraFilesMap metadata{{"predictor.txt", ""}};
    model_->module = torch::jit::load(settings.checkpoint, torch::kCPU, metadata);
    model_->module.eval();
    std::string version, method;
    double step;
    int count;
    std::istringstream header(metadata.at("predictor.txt"));
    if (!(header >> version >> method >> history_ >> step >> count) ||
        version != "uav-torch-v1" || method != algorithm || history_ < 2 || history_ > 10000 ||
        !std::isfinite(step) || std::abs(step - settings.step) > 1e-7 || count != settings.count)
      throw std::invalid_argument("TorchScript model name/history/horizon does not match settings");
#else
    (void)algorithm;
    throw std::runtime_error("LIMM and GRU require building the C++ predictor with LibTorch (Torch_DIR)");
#endif
  }

  LearnedPredictor::~LearnedPredictor() = default;

  void LearnedPredictor::update(const Observation &observation)
  {
    observation.validate();
    if (last_timestamp_ && observation.timestamp <= *last_timestamp_)
      throw std::invalid_argument("Neural observations must increase in time");
    // Start a new sampling grid if a sample is more than half an interval late.
    if (!last_timestamp_ || observation.timestamp > next_sample_ + .5 * settings_.step)
    {
      reset();
      next_sample_ = observation.timestamp;
    }
    last_timestamp_ = observation.timestamp;
    // Only observations that reach a grid point can produce a new forecast.
    sampled_ = observation.timestamp + 1e-7 >= next_sample_;
    if (!sampled_) return;
    positions_.push_back(observation.position);
    if (positions_.size() > history_) positions_.pop_front();
    next_sample_ += settings_.step;
  }

  bool LearnedPredictor::ready() const { return sampled_ && positions_.size() == history_; }

  void LearnedPredictor::reset()
  {
    positions_.clear();
    last_timestamp_.reset();
    sampled_ = false;
  }

  PositionTrajectory LearnedPredictor::predict(double step, int count) const
  {
#ifdef UAV_PREDICTOR_TORCH
    validateHorizon(step, count);
    if (!ready()) throw std::logic_error("Neural predictor is warming up or between sample times");
    if (count != settings_.count || std::abs(step - settings_.step) > 1e-7)
      throw std::invalid_argument("Prediction horizon must match the exported model");
    const c10::InferenceMode guard;
    // Input layout is [batch, history, xyz], relative to the oldest position in the window.
    auto input = torch::empty({1, static_cast<long>(history_), 3}, torch::kFloat32);
    auto history = input.accessor<float, 3>();
    const auto &origin = positions_.front();
    for (std::size_t i = 0; i < history_; ++i)
      for (int axis = 0; axis < 3; ++axis)
        history[0][i][axis] = static_cast<float>(positions_[i][axis] - origin[axis]);
    const auto result = model_->module.forward({input}).toTensor().contiguous();
    if (result.dim() != 3 || result.size(0) != 1 || result.size(1) != count ||
        result.size(2) != 3 || result.scalar_type() != torch::kFloat32 ||
        !torch::isfinite(result).all().item<bool>())
      throw std::runtime_error("Invalid TorchScript prediction output");
    // The graph returns [batch, lead time, xyz] relative to the same origin.
    const auto values = result.accessor<float, 3>();
    PositionTrajectory positions;
    for (int i = 0; i < count; ++i)
      positions.push_back(origin + Eigen::Vector3d(values[0][i][0], values[0][i][1], values[0][i][2]));
    return positions;
#else
    (void)step;
    (void)count;
    throw std::logic_error("LibTorch backend is unavailable");
#endif
  }
}

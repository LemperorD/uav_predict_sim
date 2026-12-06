/// @file
/// @brief 按固定时间网格缓存观测并在 C++ 中运行 TorchScript 推理。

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
    // 模型文件中的元数据记录算法标识、历史长度与固定预测时间网格。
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
    // 观测比下个采样点晚超过半个采样间隔时，清空历史并重建采样网格。
    if (!last_timestamp_ || observation.timestamp > next_sample_ + .5 * settings_.step)
    {
      reset();
      next_sample_ = observation.timestamp;
    }
    last_timestamp_ = observation.timestamp;
    // 观测时间到达采样点时才将位置加入窗口并允许生成新预测。
    sampled_ = observation.timestamp + 1e-7 >= next_sample_;
    if (!sampled_) return;
    positions_.push_back(observation.position);
    if (positions_.size() > history_) positions_.pop_front();
    // 在原网格上递增采样时刻，避免把观测的到达抖动累积到后续间隔。
    next_sample_ += settings_.step;
  }

  // 当前帧必须落在采样节拍上，且历史窗口已达到导出模型要求的长度。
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
    // 输入形状为 [批大小, 历史帧数, 三维坐标]，位置以窗口第一帧为原点。
    auto input = torch::empty({1, static_cast<long>(history_), 3}, torch::kFloat32);
    auto history = input.accessor<float, 3>();
    const auto &origin = positions_.front();
    for (std::size_t i = 0; i < history_; ++i)
      for (int axis = 0; axis < 3; ++axis)
        history[0][i][axis] = static_cast<float>(positions_[i][axis] - origin[axis]);
    // 导出的 LIMM 模型从历史位置构造差分特征，融合各运动模式的速度，再积分得到位置。
    // 导出的 GRU 模型先用滑窗拟合速度，再预测相对末帧拟合速度的修正量并逐步积分。
    const auto result = model_->module.forward({input}).toTensor().contiguous();
    if (result.dim() != 3 || result.size(0) != 1 || result.size(1) != count ||
        result.size(2) != 3 || result.scalar_type() != torch::kFloat32 ||
        !torch::isfinite(result).all().item<bool>())
      throw std::runtime_error("Invalid TorchScript prediction output");
    // 模型输出形状为 [批大小, 预测点数, 三维坐标]，采用相同的局部原点。
    const auto values = result.accessor<float, 3>();
    PositionTrajectory positions;
    // 把窗口第一帧的位置加回每个预测点，转换到世界坐标系。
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

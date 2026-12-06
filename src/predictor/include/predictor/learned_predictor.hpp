/// @file
/// @brief TorchScript 预测器接口和模型配置。

#pragma once

#include <deque>
#include <memory>
#include <string>

#include "core/predictor.hpp"

namespace predictor
{
  /// @brief 神经网络模型路径和固定预测时间网格。
  struct LearningSettings
  {
    std::string checkpoint;  ///< 导出的模型文件路径。
    double step = .1;  ///< 神经网络采样间隔与预测步长，单位为秒。
    int count = 20;  ///< 神经网络每次输出的预测位置点数。
  };

  /// @brief 将等间隔采样的相对位置历史送入 TorchScript 模型。
  class LearnedPredictor final : public Predictor
  {
   public:
    /**
     * @param[in] algorithm 模型元数据中的算法标识，取 limm 或 gru。
     * @param[in] settings 模型文件及预测时间网格，须和导出时的配置一致。
     * @throws std::invalid_argument 预测时域或模型元数据无效时抛出。
     * @throws std::runtime_error 构建时未启用 LibTorch 后端时抛出。
     */
    LearnedPredictor(const std::string &algorithm, const LearningSettings &settings);
    ~LearnedPredictor() override;
    void update(const Observation &observation) override;
    PositionTrajectory predict(double step, int count) const override;
    bool ready() const override;
    void reset() override;

   private:
    struct Model;
    std::unique_ptr<Model> model_;
    LearningSettings settings_;
    std::deque<Eigen::Vector3d> positions_;
    std::optional<double> last_timestamp_;
    double next_sample_ = 0.;
    std::size_t history_ = 0;
    bool sampled_ = false;
  };
}

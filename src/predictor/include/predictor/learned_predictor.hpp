/// @file
/// @brief TorchScript predictor interface and model settings.

#pragma once

#include <deque>
#include <memory>
#include <string>

#include "core/predictor.hpp"

namespace predictor
{
  /// @brief Exported model path and forecast grid for neural predictors.
  struct LearningSettings
  {
    std::string checkpoint;  ///< Path to the exported model.
    double step = .1;  ///< Neural sampling and forecast interval in seconds.
    int count = 20;  ///< Number of forecast positions in the neural model output.
  };

  /// @brief Run a TorchScript model on a fixed-rate history of relative XYZ positions.
  class LearnedPredictor final : public Predictor
  {
   public:
    /**
     * @param[in] algorithm Model identifier expected in the checkpoint metadata, limm or gru.
     * @param[in] settings Checkpoint and prediction grid, which must agree with the export.
     * @throws std::invalid_argument If the requested horizon or model metadata is invalid.
     * @throws std::runtime_error If the LibTorch backend is unavailable.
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

#pragma once

#include <deque>
#include <memory>
#include <string>

#include "core/predictor.hpp"

namespace predictor
{
  struct LearningSettings
  {
    std::string checkpoint;
    double step = .1;
    int count = 20;
  };

  // Native C++ TorchScript inference. The exported graph consumes sampled positions.
  class LearnedPredictor final : public Predictor
  {
   public:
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

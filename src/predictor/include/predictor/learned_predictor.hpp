#pragma once
#include "core/predictor.hpp"
#include <string>

namespace predictor {
struct LearningSettings {
  std::string python, worker, checkpoint;
  double step = .1;
  int count = 10;
};
// Isolated Python runtime; only timestamp/noisy pose crosses this boundary.
class LearnedPredictor final : public Predictor {
 public:
  LearnedPredictor(const std::string &algorithm, const LearningSettings &settings);
  ~LearnedPredictor() override;
  void update(const Observation &observation) override;
  PositionTrajectory predict(double step, int count) const override;
  bool ready() const override { return !future_.empty(); }
  void reset() override;
 private:
  std::string exchange(const std::string &request);
  std::string readLine();
  void closeWorker();
  LearningSettings settings_;
  int socket_ = -1, pid_ = -1;
  PositionTrajectory future_;
};
}

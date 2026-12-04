#pragma once

#include <deque>

#include "core/predictor.hpp"

namespace predictor
{
  // Fit the latest noisy positions in a window ending at the prediction time.
  class KinematicPredictor final : public Predictor
  {
   public:
    explicit KinematicPredictor(bool constant_acceleration);
    void update(const Observation &observation) override;
    PositionTrajectory predict(double step, int count) const override;
    bool ready() const override;
    void reset() override;

   private:
    bool constant_acceleration_;
    std::deque<Observation> history_;
  };
}

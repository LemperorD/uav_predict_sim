/// @file
/// @brief Position-only kinematic baselines.

#pragma once

#include <deque>

#include "core/predictor.hpp"

namespace predictor
{
  /// @brief Fit constant velocity or acceleration to recent positions by least squares.
  class KinematicPredictor final : public Predictor
  {
   public:
    /// @param[in] constant_acceleration Fit a quadratic when true or a line when false.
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

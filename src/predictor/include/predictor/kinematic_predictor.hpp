/// @file
/// @brief 仅用位置观测的运动学基线。

#pragma once

#include <deque>

#include "core/predictor.hpp"

namespace predictor
{
  /// @brief 用最小二乘法拟合近期位置，按匀速或匀加速模型外推。
  class KinematicPredictor final : public Predictor
  {
   public:
    /// @param[in] constant_acceleration 为 true 时拟合二次曲线，否则拟合一次曲线。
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

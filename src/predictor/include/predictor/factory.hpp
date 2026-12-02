#pragma once

#include <memory>
#include <string>
#include "core/predictor.hpp"
#include "predictor/Pose-KF.hpp"
#include "predictor/imm.hpp"
#include "predictor/learned_predictor.hpp"

namespace predictor
{
  // Algorithm construction is isolated here; ROS transport only owns Predictor.
  std::unique_ptr<Predictor> makePredictor(const std::string    &algorithm,
                                           const Settings       &imm_settings  = {},
                                           bool                  use_attitude  = true,
                                           const PoseKFSettings &pose_settings = {},
                                           const LearningSettings &learning = {});
}  // namespace predictor

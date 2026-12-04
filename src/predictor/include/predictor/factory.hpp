#pragma once

#include <memory>
#include <string>
#include "core/predictor.hpp"
#include "predictor/Pose-KF.hpp"
#include "predictor/dynamics_predictor.hpp"
#include "predictor/learned_predictor.hpp"

namespace predictor
{
  std::unique_ptr<Predictor> makePredictor(const std::string &algorithm,
                                           bool use_attitude = true,
                                           const PoseKFSettings &pose_settings = {},
                                           const DynamicsSettings &dynamics = {},
                                           const LearningSettings &learning = {});
}

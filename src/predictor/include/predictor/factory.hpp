/// @file
/// @brief Shared predictor factory declaration.

#pragma once

#include <memory>
#include <string>
#include "core/predictor.hpp"
#include "predictor/Pose-KF.hpp"
#include "predictor/dynamics_predictor.hpp"
#include "predictor/learned_predictor.hpp"

namespace predictor
{
  /**
   * @brief Construct the requested predictor for streaming or offline replay.
   * @param[in] algorithm One of cv, ca, pose_kf, dynamics, limm, gru, gpr or dynamics_gp.
   * @param[in] use_attitude Whether the caller will provide orientation observations.
   * @param[in] pose_settings Kalman filter parameters for pose_kf.
   * @param[in] dynamics Dynamics parameters and warm-up window for dynamics and Gaussian models.
   * @param[in] learning Checkpoint path for learned models, with fixed step and count for LIMM/GRU.
   * @return Predictor with empty observation history, owned by the caller.
   * @throws std::invalid_argument If the name is unknown, a pose model lacks attitude input,
   *         or the selected predictor rejects its configuration.
   */
  std::unique_ptr<Predictor> makePredictor(const std::string &algorithm,
                                           bool use_attitude = true,
                                           const PoseKFSettings &pose_settings = {},
                                           const DynamicsSettings &dynamics = {},
                                           const LearningSettings &learning = {});
}

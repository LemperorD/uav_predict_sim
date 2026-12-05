/// @file
/// @brief Shared predictor selection for the ROS node and offline replay.

#include "predictor/factory.hpp"
#include "predictor/gaussian_predictor.hpp"
#include "predictor/kinematic_predictor.hpp"

namespace predictor
{
  std::unique_ptr<Predictor> makePredictor(const std::string &algorithm,
                                           bool use_attitude,
                                           const PoseKFSettings &pose_settings,
                                           const DynamicsSettings &dynamics,
                                           const LearningSettings &learning)
  {
    if (algorithm == "cv" || algorithm == "ca")
      return std::make_unique<KinematicPredictor>(algorithm == "ca");
    if (algorithm == "pose_kf" || algorithm == "dynamics")
    {
      if (!use_attitude) throw std::invalid_argument(algorithm + " requires pose observations");
      if (algorithm == "pose_kf") return std::make_unique<PoseKF>(pose_settings);
      return std::make_unique<DynamicsPredictor>(dynamics);
    }
    if (algorithm == "limm" || algorithm == "gru")
      return std::make_unique<LearnedPredictor>(algorithm, learning);
    // Both GP variants share the inference code and differ in their reference pose construction.
    if (algorithm == "gpr" || algorithm == "dynamics_gp")
    {
      if (!use_attitude) throw std::invalid_argument(algorithm + " requires pose observations");
      return std::make_unique<GaussianPredictor>(learning.checkpoint, algorithm == "dynamics_gp", dynamics);
    }
    throw std::invalid_argument("Unknown prediction_algorithm: " + algorithm);
  }
}

/// @file
/// @brief ROS 节点与离线回放共用的预测器选择入口。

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
    if (algorithm == "pose_kf" || algorithm == "dynamics" || algorithm == "dynamics_intent")
    {
      if (!use_attitude) throw std::invalid_argument(algorithm + " requires pose observations");
      if (algorithm == "pose_kf") return std::make_unique<PoseKF>(pose_settings);
      auto settings = dynamics;
      if (algorithm == "dynamics_intent" && settings.intent_window == 0.)
        settings.intent_window = DynamicsSettings::default_intent_window;
      return std::make_unique<DynamicsPredictor>(settings);
    }
    if (algorithm == "limm" || algorithm == "gru")
      return std::make_unique<LearnedPredictor>(algorithm, learning);
    if (const auto mode = gaussianMode(algorithm))
    {
      if (!use_attitude) throw std::invalid_argument(algorithm + " requires pose observations");
      return std::make_unique<GaussianPredictor>(learning.checkpoint, *mode, dynamics);
    }
    throw std::invalid_argument("Unknown prediction_algorithm: " + algorithm);
  }
}

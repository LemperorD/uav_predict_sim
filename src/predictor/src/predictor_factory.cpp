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
    if (algorithm == "pose_kf" || algorithm == "dynamics")
    {
      if (!use_attitude) throw std::invalid_argument(algorithm + " requires pose observations");
      if (algorithm == "pose_kf") return std::make_unique<PoseKF>(pose_settings);
      return std::make_unique<DynamicsPredictor>(dynamics);
    }
    if (algorithm == "limm" || algorithm == "gru")
      return std::make_unique<LearnedPredictor>(algorithm, learning);
    // 两种高斯过程预测共用推理逻辑，各自采用不同的参考位姿。
    if (algorithm == "gpr" || algorithm == "dynamics_gp")
    {
      if (!use_attitude) throw std::invalid_argument(algorithm + " requires pose observations");
      return std::make_unique<GaussianPredictor>(learning.checkpoint, algorithm == "dynamics_gp", dynamics);
    }
    throw std::invalid_argument("Unknown prediction_algorithm: " + algorithm);
  }
}

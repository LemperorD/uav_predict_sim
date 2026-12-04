#include "predictor/factory.hpp"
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
    if (algorithm == "limm" || algorithm == "hybrid" || algorithm == "gru" ||
        algorithm == "gru_position" || algorithm == "learned_ca")
    {
      if (algorithm != "limm" && !use_attitude)
        throw std::invalid_argument("Pose learning requires use_attitude: true");
      return std::make_unique<LearnedPredictor>(algorithm, learning);
    }
    throw std::invalid_argument("Unknown prediction_algorithm: " + algorithm);
  }
}

#include "core/diagnostics.hpp"
#include "core/predictor.hpp"
#include "predictor/Pose-KF.hpp"
#include "predictor/factory.hpp"

#include <cmath>
#include <iostream>
#include <limits>
#include <type_traits>

namespace
{
  void require(bool ok, const char *message)
  {
    if (!ok)
    {
      throw std::runtime_error(message);
    }
  }

  template <class Function>
  void rejects(Function function, const char *message)
  {
    try
    {
      function();
    }
    catch (const std::exception &)
    {
      return;
    }
    throw std::runtime_error(message);
  }

  // A completely different three-state, position-only algorithm with no diagnostics.
  class HoldPosition final : public predictor::Predictor
  {
   public:
    void update(const predictor::Observation &observation) override
    {
      observation.validate();
      position_ = observation.position;
    }
    predictor::PositionTrajectory predict(double step, int count) const override
    {
      validateHorizon(step, count);
      if (!position_)
      {
        throw std::logic_error("Not initialized");
      }
      return predictor::PositionTrajectory(count, *position_);
    }
    void reset() override { position_.reset(); }

   private:
    std::optional<Eigen::Vector3d> position_;
  };
}  // namespace

int main()
{
  static_assert(std::is_abstract_v<predictor::Predictor>);
  static_assert(std::has_virtual_destructor_v<predictor::Predictor>);
  static_assert(!std::is_abstract_v<predictor::PoseKF>);
  static_assert(std::is_base_of_v<predictor::Predictor, predictor::PoseKF>);
  static_assert(
      std::is_same_v<decltype(std::declval<const predictor::Predictor &>().predict(.1, 2)),
                     std::vector<Eigen::Vector3d>>);
  try
  {
    // 覆盖零角、小角度与接近半周的非坐标轴旋转，检查映射方向和主值分支。
    const Eigen::Vector3d axis = Eigen::Vector3d(1., -2., 3.).normalized();
    for (double angle : {0., 1e-12, .7, std::acos(-1.) - 1e-8})
    {
      const auto rotation = predictor::rotationExp(angle * axis);
      const auto expected = Eigen::AngleAxisd(angle, axis).toRotationMatrix();
      require((rotation - expected).norm() < 1e-14, "SO(3) exponential rotation mismatch");
      require((predictor::rotationLog(rotation) - angle * axis).norm() < 1e-14,
              "SO(3) logarithm principal rotation mismatch");
    }

    std::unique_ptr<predictor::Predictor> minimal = std::make_unique<HoldPosition>();
    predictor::Observation                observation;
    observation.timestamp = 10;
    observation.position  = {1, 2, 3};
    minimal->update(observation);  // No velocity, attitude, covariance or model weights required.
    require(dynamic_cast<predictor::DiagnosticsProvider *>(minimal.get()) == nullptr,
            "Diagnostics must be optional");
    const auto held = minimal->predict(.1, 7);
    require(held.size() == 7 && held.back() == observation.position,
            "Position-only backend must work through the same interface");
    minimal->reset();
    rejects([&] { minimal->predict(.1, 1); }, "Reset must discard initialized state");

    for (const auto *name : {"cv", "ca", "pose_kf", "dynamics", "dynamics_intent"})
    {
      auto algorithm = predictor::makePredictor(name);
      rejects([&] { algorithm->predict(.1, 1); }, "Uninitialized prediction must fail");
      for (int i = 0; i < 30; ++i)
      {
        observation.timestamp = 100 + i * .04;
        observation.position = {2 + i * .04, -1, 4};
        observation.orientation = Eigen::Quaterniond::Identity();
        algorithm->update(observation);
      }
      require(algorithm->ready(), "Prediction should be ready");
      const auto positions = algorithm->predict(.05, 20);
      require(positions.size() == 20 && positions.back().allFinite(), "Invalid prediction");
      require((positions.back() - algorithm->predict(.05, 20).back()).norm() == 0,
              "Predict must not advance online state");
      rejects([&] { algorithm->update(observation); }, "Duplicate timestamps must fail");
      rejects([&] { algorithm->predict(0., 1); }, "Zero step must fail");
      algorithm->reset();
      require(!algorithm->ready() || std::string(name) == "pose_kf",
              "Reset must discard warmup");
      rejects([&] { algorithm->predict(.1, 1); }, "Reset must require new observations");
    }
    rejects([] { predictor::makePredictor("imm"); }, "Retired baseline must fail");
    auto dynamics = predictor::DynamicsPredictor();
    observation.orientation = Eigen::Quaterniond::Identity();
    observation.position = {2., 3., 4.};
    for (int i = 0; i <= 25; ++i)
    {
      observation.timestamp = 100 + .02 * i;
      dynamics.update(observation);
    }
    const auto hover = dynamics.predictStates(.1, 20);
    require((hover.back().position - observation.position).norm() < 1e-8,
            "Hover balances gravity and thrust");
    require((hover.back().rotation - Eigen::Matrix3d::Identity()).norm() < 1e-8,
            "Zero body rate holds attitude");

    predictor::DynamicsSettings refined_settings;
    refined_settings.derivative_window = .8;
    refined_settings.thrust_derivative_weight = 1.;
    refined_settings.rotational_derivative_weight = 1.;
    refined_settings.thrust_decay_time = .3;
    refined_settings.rotational_input_decay_time = .2;
    predictor::DynamicsPredictor refined(refined_settings);
    // 解析匀加速和匀角加速轨迹验证窗口右端的二阶导数与衰减初值。
    for (int i = 0; i <= 50; ++i)
    {
      const double t = i * .02;
      observation.timestamp = t;
      observation.position = {0., 0., .4 * t * t};
      observation.orientation = Eigen::Quaterniond(Eigen::AngleAxisd(.3 * t * t, Eigen::Vector3d::UnitZ()));
      refined.update(observation);
    }
    const auto origin = refined.state();
    require(std::abs(origin.specific_thrust - (refined_settings.gravity + .8)) < 1e-9,
            "Endpoint fit must recover specific thrust");
    require((origin.rotational_input - .6 * Eigen::Vector3d::UnitZ()).norm() < 1e-9,
            "Endpoint fit must recover the body-frame angular input");
    const auto future = refined.predictStates(.1, 10);
    require(std::abs(future.back().specific_thrust -
                     (refined_settings.gravity + .8 * std::exp(-1. / .3))) < 1e-9,
            "Specific thrust must decay toward hover thrust");
    require((future.back().rotational_input - .6 * std::exp(-1. / .2) * Eigen::Vector3d::UnitZ()).norm() < 1e-9,
            "Angular input must decay toward zero");
    require(refined.state().specific_thrust == origin.specific_thrust,
            "Forecast must preserve the current fitted state");
    refined.reset();
    refined.update(observation);
    require(refined.state().specific_thrust == refined_settings.gravity,
            "Reset must clear the differentiation history");

    // 匀速转弯的加速度指向圆心，可从近期位姿估计恢复趋势。
    auto intent = predictor::makePredictor("dynamics_intent", true, {}, refined_settings);
    predictor::DynamicsPredictor reference(refined_settings);
    const auto circlePosition = [](double t) {
      return Eigen::Vector3d(4. * std::cos(.7 * t), 4. * std::sin(.7 * t), 2.);
    };
    for (int i = 0; i <= 200; ++i)
    {
      observation.timestamp = i * .02;
      observation.position = circlePosition(observation.timestamp);
      Eigen::Vector3d force = -.7 * .7 * observation.position;
      force.z() = refined_settings.gravity;
      observation.orientation = Eigen::Quaterniond::FromTwoVectors(Eigen::Vector3d::UnitZ(), force);
      intent->update(observation);
      reference.update(observation);
    }
    const auto &with_intent = dynamic_cast<const predictor::DynamicsPredictor &>(*intent);
    const auto turn = with_intent.predictStates(.02, 100);
    const auto known_position = circlePosition(6.);
    require((turn.back().position - known_position).norm() <
                (reference.predict(.02, 100).back() - known_position).norm(),
            "The measured restoring trend must improve steady-turn propagation");
    const auto &point = turn[35];
    const Eigen::Vector3d numerical_acceleration = (turn[36].velocity - turn[34].velocity) / .04;
    const Eigen::Vector3d force_acceleration = point.specific_thrust * point.rotation.col(2) -
                                              refined_settings.gravity * Eigen::Vector3d::UnitZ();
    require((numerical_acceleration - force_acceleration).norm() < 2e-3,
            "Predicted position dynamics must agree with the reported thrust and attitude");
    const Eigen::Vector3d numerical_alpha = (turn[36].body_rate - turn[34].body_rate) / .04;
    require((numerical_alpha - point.rotational_input).norm() < 2e-3,
            "Predicted rotation input must agree with the derivative of body rate");
    rejects([] { predictor::makePredictor("dynamics_intent", false); }, "Intent requires pose observations");
    rejects([] { predictor::makePredictor("unimplemented"); }, "Unknown algorithms must fail");
  }
  catch (const std::exception &error)
  {
    std::cerr << error.what() << '\n';
    return 1;
  }
  return 0;
}

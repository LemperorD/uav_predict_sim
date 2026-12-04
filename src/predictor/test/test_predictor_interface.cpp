#include "core/diagnostics.hpp"
#include "core/predictor.hpp"
#include "predictor/Pose-KF.hpp"
#include "predictor/factory.hpp"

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

    for (const auto *name : {"cv", "ca", "pose_kf", "dynamics"})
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
    rejects([] { predictor::makePredictor("unimplemented"); }, "Unknown algorithms must fail");
  }
  catch (const std::exception &error)
  {
    std::cerr << error.what() << '\n';
    return 1;
  }
  return 0;
}

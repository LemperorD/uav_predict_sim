#pragma once

#include <deque>
#include <string>

#include "predictor/dynamics_predictor.hpp"

namespace predictor
{
  using GaussianInput = Eigen::Matrix<double, 13, 1>;
  using PoseCovariance = Eigen::Matrix<double, 6, 6>;

  struct GaussianFeature
  {
    GaussianInput input;
    Eigen::Vector3d reference_position;
    Eigen::Matrix3d reference_rotation;
  };

  struct GaussianPose
  {
    Eigen::Vector3d position;
    Eigen::Quaterniond orientation;
    // World XYZ position error and right-local attitude error in radians.
    PoseCovariance covariance;
  };

  // Shared feature construction for offline training and streaming deployment.
  class GaussianFeatures
  {
   public:
    GaussianFeatures(bool dynamics_residual, DynamicsSettings settings);
    void update(const Observation &observation);
    void reset();
    bool ready() const;
    std::vector<GaussianFeature> future(double step, int count) const;

   private:
    bool dynamics_residual_;
    DynamicsSettings settings_;
    std::deque<Observation> poses_;
  };

  class GaussianPredictor final : public Predictor
  {
   public:
    GaussianPredictor(const std::string &weights, bool dynamics_residual, DynamicsSettings settings);
    void update(const Observation &observation) override;
    void reset() override;
    bool ready() const override;
    PositionTrajectory predict(double step, int count) const override;
    std::vector<GaussianPose> predictPoses(double step, int count) const;
    // Stacked forecast covariance in time order, with the same coordinates as GaussianPose.
    Eigen::MatrixXd predictJointCovariance(double step, int count) const;

   private:
    Eigen::VectorXd kernelVector(const GaussianInput &normalized) const;

    GaussianFeatures features_;
    GaussianInput center_, scale_;
    Eigen::Matrix<double, 6, 1> output_center_;
    Eigen::MatrixXd inputs_, coefficients_, lower_;
    PoseCovariance output_covariance_;
    double length_, scatter_;
  };
}

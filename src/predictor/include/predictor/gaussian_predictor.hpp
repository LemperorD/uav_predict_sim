/// @file
/// @brief Gaussian process features and pose forecast interface.

#pragma once

#include <deque>
#include <string>

#include "predictor/dynamics_predictor.hpp"

namespace predictor
{
  /// @brief Displacement, relative rotation, velocity and body rate (XYZ each), then lead time.
  using GaussianInput = Eigen::Matrix<double, 13, 1>;
  using PoseCovariance = Eigen::Matrix<double, 6, 6>;

  /// @brief One model input and the nominal pose to which its predicted correction is applied.
  struct GaussianFeature
  {
    GaussianInput input;
    Eigen::Vector3d reference_position;
    Eigen::Matrix3d reference_rotation;
  };

  /// @brief Mean pose and marginal covariance for one future time.
  struct GaussianPose
  {
    Eigen::Vector3d position;
    Eigen::Quaterniond orientation;
    /// Covariance of world XYZ position error and right-local attitude error in radians.
    PoseCovariance covariance;
  };

  /// @brief Build identical Gaussian inputs for offline training and streaming inference.
  class GaussianFeatures
  {
   public:
    /**
     * @param[in] dynamics_residual Use a dynamics rollout as the reference pose when true.
     * @param[in] settings History span and parameters for the optional dynamics rollout.
     */
    GaussianFeatures(bool dynamics_residual, DynamicsSettings settings);

    /**
     * @brief Append a pose and trim history around the configured warm-up span.
     * @param[in] observation Finite position and nonzero orientation with an increasing timestamp.
     * @throws std::invalid_argument If the pose is invalid or its timestamp fails to increase.
     */
    void update(const Observation &observation);
    /// @brief Clear the retained poses.
    void reset();
    /// @return Whether there are at least two poses spanning the configured warm-up interval.
    bool ready() const;

    /**
     * @brief Build each future input relative to the last pose or a dynamics rollout.
     * @param[in] step Time in seconds between future samples.
     * @param[in] count Positive number of future samples.
     * @return One feature and reference pose per forecast time, in increasing time order.
     * @throws std::logic_error If the history has not reached the warm-up span.
     */
    std::vector<GaussianFeature> future(double step, int count) const;

   private:
    bool dynamics_residual_;
    DynamicsSettings settings_;
    std::deque<Observation> poses_;
  };

  /// @brief Predict pose corrections and covariance with an exported Gaussian process model.
  class GaussianPredictor final : public Predictor
  {
   public:
    /**
     * @param[in] weights Path to the exported uav-gp-v1 coefficients.
     * @param[in] dynamics_residual Use a dynamics rollout when true or the latest pose when false.
     * @param[in] settings Warm-up span and parameters for the optional dynamics rollout.
     * @throws std::invalid_argument If model metadata, covariance or scales fail validation.
     * @throws std::runtime_error If the coefficient payload is malformed.
     */
    GaussianPredictor(const std::string &weights, bool dynamics_residual, DynamicsSettings settings);
    void update(const Observation &observation) override;
    void reset() override;
    bool ready() const override;
    PositionTrajectory predict(double step, int count) const override;
    /**
     * @brief Forecast each mean pose and its marginal covariance.
     * @param[in] step Time in seconds between returned poses.
     * @param[in] count Number of future poses to return.
     * @return Poses with covariance, ordered from the earliest future time.
     */
    std::vector<GaussianPose> predictPoses(double step, int count) const;

    /**
     * @brief Compute the full forecast covariance across all requested times.
     * @param[in] step Time in seconds between future samples.
     * @param[in] count Number of future samples.
     * @return A square matrix of time-ordered 6-by-6 blocks in GaussianPose coordinates.
     */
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

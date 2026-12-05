/// @file
/// @brief Common observation and position forecast contract.

#ifndef PREDICTOR_CORE_PREDICTOR_HPP
#define PREDICTOR_CORE_PREDICTOR_HPP

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <vector>

namespace predictor
{
  /**
   * @brief One timestamped motion observation in SI units.
   * @details Each predictor chooses which optional measurements it consumes.
   */
  struct Observation
  {
    double                         timestamp = 0;  ///< Seconds, strictly increasing per update.
    Eigen::Vector3d                position  = Eigen::Vector3d::Zero();  ///< World XYZ in metres.
    std::optional<Eigen::Vector3d> velocity;  ///< World-frame velocity in m/s.
    std::optional<Eigen::Vector3d> acceleration;  ///< World-frame acceleration in m/s².
    std::optional<Eigen::Quaterniond> orientation;  ///< Rotation from body frame to world frame.
    std::optional<Eigen::Vector3d>    angular_velocity;  ///< Body-frame angular velocity in rad/s.

    /**
     * @brief Check the two fields required by every predictor.
     * @throws std::invalid_argument If the timestamp or any position component is nonfinite.
     */
    void validate() const
    {
      if (!std::isfinite(timestamp) || !position.allFinite())
      {
        throw std::invalid_argument("Observation requires finite timestamp and position");
      }
    }
  };

  /// @brief World-frame XYZ positions at t + step through t + count * step, excluding t.
  using PositionTrajectory = std::vector<Eigen::Vector3d>;

  /// @brief Common streaming interface for ingesting observations and forecasting positions.
  class Predictor
  {
   public:
    virtual ~Predictor()                                              = default;

    /**
     * @brief Ingest an observation and advance the predictor's history or estimate.
     * @param[in] observation Sample with an increasing timestamp and model-required fields.
     */
    virtual void               update(const Observation &observation) = 0;

    /**
     * @brief Forecast positions from the latest observation or model sampling time.
     * @param[in] step Interval in seconds between returned positions.
     * @param[in] count Number of positions to return, from 1 to 10000.
     * @return Exactly @p count finite world-frame positions in increasing time order.
     * @throws std::invalid_argument If the prediction horizon is invalid for the model.
     * @throws std::logic_error If the model lacks the observations needed to predict.
     */
    virtual PositionTrajectory predict(double step, int count) const  = 0;

    /// @return Whether the model-specific history and sampling conditions are met, if implemented.
    virtual bool               ready() const { return true; }

    /// @brief Clear the observation history and runtime state before starting a new sequence.
    virtual void               reset()                                = 0;

   protected:
    /**
     * @brief Check the common prediction horizon limits.
     * @param[in] step Prediction interval in seconds.
     * @param[in] count Number of future samples.
     * @throws std::invalid_argument If @p step is nonfinite or nonpositive, @p count is outside
     *         [1, 10000], or their product is nonfinite.
     */
    static void validateHorizon(double step, int count)
    {
      if (!std::isfinite(step) || step <= 0 || count <= 0 || count > 10000 ||
          !std::isfinite(step * count))
      {
        throw std::invalid_argument(
            "Prediction requires positive finite step and count in [1,10000]");
      }
    }
  };
}  // namespace predictor

#endif  // PREDICTOR_CORE_PREDICTOR_HPP

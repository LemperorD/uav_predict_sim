/// @file
/// @brief 统一的观测输入与位置预测接口。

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
   * @brief 一帧带时间戳的运动观测，采用国际单位制。
   * @details 各预测器按自身模型选用所需的可选观测字段。
   */
  struct Observation
  {
    double                         timestamp = 0;  ///< 时间戳，单位为秒，相邻更新之间严格递增。
    Eigen::Vector3d                position  = Eigen::Vector3d::Zero();  ///< 世界坐标系下的三维位置，单位为米。
    std::optional<Eigen::Vector3d> velocity;  ///< 世界坐标系下的速度，单位为米每秒。
    std::optional<Eigen::Vector3d> acceleration;  ///< 世界坐标系下的加速度，单位为米每二次方秒。
    std::optional<Eigen::Quaterniond> orientation;  ///< 从机体坐标系到世界坐标系的旋转。
    std::optional<Eigen::Vector3d>    angular_velocity;  ///< 机体系角速度，单位为弧度每秒。

    /**
     * @brief 检查所有预测器共用的时间戳和位置。
     * @throws std::invalid_argument 时间戳或任一位置分量为非有限值时抛出。
     */
    void validate() const
    {
      if (!std::isfinite(timestamp) || !position.allFinite())
      {
        throw std::invalid_argument("Observation requires finite timestamp and position");
      }
    }
  };

  /// @brief 从 t + step 到 t + count * step 的世界坐标系位置序列。
  using PositionTrajectory = std::vector<Eigen::Vector3d>;

  /// @brief 接收连续观测并预测未来位置的统一接口。
  class Predictor
  {
   public:
    virtual ~Predictor()                                              = default;

    /**
     * @brief 接收一帧观测，更新历史缓冲区或当前状态估计。
     * @param[in] observation 时间戳较上一帧递增的观测，含所选模型需要的字段。
     */
    virtual void               update(const Observation &observation) = 0;

    /**
     * @brief 以最近一次有效观测或模型采样时刻为起点预测位置。
     * @param[in] step 相邻预测点之间的时间间隔，单位为秒。
     * @param[in] count 预测点数，取值范围为 1 至 10000。
     * @return 按时间递增排列的 @p count 个有限的世界坐标系位置。
     * @throws std::invalid_argument 预测步长或点数超出模型允许范围时抛出。
     * @throws std::logic_error 观测积累不足以预测时抛出。
     */
    virtual PositionTrajectory predict(double step, int count) const  = 0;

    /// @return 模型是否已满足历史长度与采样条件，默认返回 true。
    virtual bool               ready() const { return true; }

    /// @brief 开始新序列前清除观测历史和运行状态。
    virtual void               reset()                                = 0;

   protected:
    /**
     * @brief 检查预测步长和点数是否满足通用限制。
     * @param[in] step 预测点之间的时间间隔，单位为秒。
     * @param[in] count 要输出的未来采样点数。
     * @throws std::invalid_argument 当 @p step 不是正有限数、@p count 超出 1 至 10000，
     *         或两者乘积为非有限值时抛出。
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

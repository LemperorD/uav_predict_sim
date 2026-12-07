/// @file
/// @brief 高斯过程特征与位姿预测接口。

#pragma once

#include <deque>
#include <string>
#include <string_view>

#include "predictor/dynamics_predictor.hpp"

namespace predictor
{
  /// @brief 依次为位移、相对旋转、速度、机体系角速度（各三维）和预测提前量。
  using GaussianInput = Eigen::Matrix<double, 13, 1>;
  using PoseCovariance = Eigen::Matrix<double, 6, 6>;

  enum class GaussianMode { pose, dynamics, intent, conditioned_intent };

  std::optional<GaussianMode> gaussianMode(std::string_view method);

  /// @brief 单个预测时刻的模型输入，以及用于叠加预测修正量的参考位姿。
  struct GaussianFeature
  {
    GaussianInput input;
    Eigen::Vector3d reference_position;
    Eigen::Matrix3d reference_rotation;
    double restoring_rate_squared = 0.;
  };

  /// @brief 单个未来时刻的平均位姿及其边缘协方差。
  struct GaussianPose
  {
    Eigen::Vector3d position;
    Eigen::Quaterniond orientation;
    /// 前三维为世界系位置误差，后三维为右乘姿态误差（弧度）。
    PoseCovariance covariance;
  };

  /// @brief 为离线训练和在线推理构造相同的高斯过程输入。
  class GaussianFeatures
  {
   public:
    /**
     * @param[in] dynamics_residual 为 true 时以动力学积分得到的位姿序列为参考。
     * @param[in] settings 历史窗口时长，以及启用动力学积分时使用的参数。
     */
    GaussianFeatures(bool dynamics_residual, DynamicsSettings settings);
    GaussianFeatures(GaussianMode mode, DynamicsSettings settings);

    /**
     * @brief 追加位姿并按预热时长裁剪历史窗口。
     * @param[in] observation 包含有限位置和非零姿态四元数的观测，时间戳必须递增。
     * @throws std::invalid_argument 位姿无效或时间戳未递增时抛出。
     */
    void update(const Observation &observation);
    /// @brief 清空已缓存的位姿。
    void reset();
    /// @return 是否已有至少两帧位姿，且首尾时间差达到预热要求。
    bool ready() const;

    /**
     * @brief 以最后一帧位姿或动力学积分结果为参考，构造每个预测时刻的输入。
     * @param[in] step 相邻预测点的时间间隔，单位为秒。
     * @param[in] count 要构造的未来样本数，须为正数。
     * @return 按时间排列的特征及参考位姿，每个预测时刻各一组。
     * @throws std::logic_error 位姿历史时长不足时抛出。
     */
    std::vector<GaussianFeature> future(double step, int count) const;

   private:
    GaussianMode mode_;
    DynamicsSettings settings_;
    std::deque<Observation> poses_;
  };

  /// @brief 用导出的高斯过程模型预测位姿修正量及其协方差。
  class GaussianPredictor final : public Predictor
  {
   public:
    /**
     * @param[in] weights uav-gp-v1 格式的模型系数文件路径。
     * @param[in] dynamics_residual 为 true 时使用动力学参考轨迹，否则以最新观测位姿为参考。
     * @param[in] settings 预热时长，以及启用动力学积分时使用的参数。
     * @throws std::invalid_argument 模型元数据、协方差或缩放参数未通过校验时抛出。
     * @throws std::runtime_error 模型系数格式不合法时抛出。
     */
    GaussianPredictor(const std::string &weights, bool dynamics_residual, DynamicsSettings settings);
    GaussianPredictor(const std::string &weights, GaussianMode mode, DynamicsSettings settings);
    void update(const Observation &observation) override;
    void reset() override;
    bool ready() const override;
    PositionTrajectory predict(double step, int count) const override;
    /**
     * @brief 预测各未来时刻的平均位姿及其边缘协方差。
     * @param[in] step 相邻预测位姿的时间间隔，单位为秒。
     * @param[in] count 要返回的未来位姿数。
     * @return 从最早预测时刻起按时间顺序排列的位姿及其协方差。
     */
    std::vector<GaussianPose> predictPoses(double step, int count) const;

    /**
     * @brief 计算所有预测时刻之间的联合位姿协方差。
     * @param[in] step 相邻预测点的时间间隔，单位为秒。
     * @param[in] count 预测点数。
     * @return 由 6×6 子块构成的方阵，每个子块对应一对时刻，坐标约定同 GaussianPose。
     */
    Eigen::MatrixXd predictJointCovariance(double step, int count) const;

   private:
    Eigen::VectorXd normalize(const GaussianFeature &point) const;
    Eigen::VectorXd kernelVector(const Eigen::Ref<const Eigen::VectorXd> &normalized) const;

    GaussianFeatures features_;
    Eigen::VectorXd center_, scale_;
    Eigen::Matrix<double, 6, 1> output_center_;
    Eigen::MatrixXd inputs_, coefficients_, lower_;
    PoseCovariance output_covariance_;
    double length_, scatter_;
  };
}

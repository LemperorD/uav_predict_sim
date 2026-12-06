/// @file
/// @brief 在线运行与离线回放共用的预测器工厂。

#pragma once

#include <memory>
#include <string>
#include "core/predictor.hpp"
#include "predictor/Pose-KF.hpp"
#include "predictor/dynamics_predictor.hpp"
#include "predictor/learned_predictor.hpp"

namespace predictor
{
  /**
   * @brief 按名称创建在线运行或离线回放使用的预测器。
   * @param[in] algorithm 算法名称，可选 cv、ca、pose_kf、dynamics、limm、gru、gpr 或 dynamics_gp。
   * @param[in] use_attitude 调用方是否提供姿态观测。
   * @param[in] pose_settings Pose-KF 的滤波参数。
   * @param[in] dynamics 动力学参数，以及动力学和高斯预测器所需的预热时长。
   * @param[in] learning 学习模型文件路径，LIMM 和 GRU 还使用其中的固定步长和点数。
   * @return 历史为空的预测器，由调用者持有。
   * @throws std::invalid_argument 算法名未知、位姿模型缺少姿态输入，
   *         或所选预测器的配置无效时抛出。
   */
  std::unique_ptr<Predictor> makePredictor(const std::string &algorithm,
                                           bool use_attitude = true,
                                           const PoseKFSettings &pose_settings = {},
                                           const DynamicsSettings &dynamics = {},
                                           const LearningSettings &learning = {});
}

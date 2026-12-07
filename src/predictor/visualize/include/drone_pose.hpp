/// @file
/// @brief 将 ROS 位姿转换为绘制无人机模型所需的变换矩阵。

#pragma once

#include <Eigen/Geometry>
#include <cmath>
#include <geometry_msgs/msg/pose.hpp>

/// @brief 最近一次有效的机体系到世界系刚体变换。
struct DronePose
{
  /**
   * @brief 把 ROS 位姿转换成机体系到世界系的齐次变换矩阵。
   * @param[in] pose 世界系位置，以及机体系到世界系的姿态四元数。
   * @return 成功时返回 true。位置或四元数无效时返回 false，沿用已保存的位姿。
   */
  bool update(const geometry_msgs::msg::Pose &pose)
  {
    const Eigen::Vector3d position(pose.position.x, pose.position.y, pose.position.z);
    Eigen::Quaterniond    q(pose.orientation.w, pose.orientation.x, pose.orientation.y,
                            pose.orientation.z);
    const double          norm = q.norm();
    if (!position.allFinite() || !q.coeffs().allFinite() || !std::isfinite(norm) || norm < 1e-12)
    {
      return false;
    }
    q.normalize();
    transform.setIdentity();
    transform.block<3, 3>(0, 0) = q.toRotationMatrix();
    transform.block<3, 1>(0, 3) = position;
    valid                       = true;
    return true;
  }

  Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();  ///< 以列为主序存储的矩阵，可直接传给 OpenGL。
  bool            valid     = false;  ///< 是否已接收过有效位姿。
};

/// @file
/// @brief C++ 预测器与 Python 离线流程共用的 Sophus 旋转映射。

#include "predictor/dynamics_predictor.hpp"

#ifdef UAV_PREDICTOR_MODERN_SOPHUS
#include <sophus/so3.hpp>
#else
#include <sophus/so3.h>
#endif

namespace
{
#ifdef UAV_PREDICTOR_MODERN_SOPHUS
  using Rotation = Sophus::SO3d;
#else
  using Rotation = Sophus::SO3;
#endif
  using RowMajorMatrix = Eigen::Matrix<double, 3, 3, Eigen::RowMajor>;
}

namespace predictor
{
  Eigen::Matrix3d rotationExp(const Eigen::Vector3d &rotation_vector)
  {
    return Rotation::exp(rotation_vector).matrix();
  }

  Eigen::Vector3d rotationLog(const Eigen::Matrix3d &rotation)
  {
    // 由 Sophus 归一化四元数，吸收连续旋转矩阵相乘产生的浮点误差。
    const Eigen::Quaterniond quaternion(rotation);
    return Rotation(quaternion).log();
  }
}

// Python 的连续数组按行存储旋转矩阵，Eigen 映射时显式指定相同布局。
extern "C" void predictor_so3_exp(const double *vector, double *matrix)
{
  Eigen::Map<RowMajorMatrix> output(matrix);
  output = predictor::rotationExp(Eigen::Map<const Eigen::Vector3d>(vector));
}

extern "C" void predictor_so3_log(const double *matrix, double *vector)
{
  Eigen::Map<Eigen::Vector3d> output(vector);
  output = predictor::rotationLog(Eigen::Map<const RowMajorMatrix>(matrix));
}

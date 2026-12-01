#pragma once

#include <ceres/ceres.h>
#include <Eigen/Dense>

class TagBodyPosePriorFactor
{
  public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    static ceres::CostFunction *Create(const Eigen::Vector3d &position,
                                       const Eigen::Quaterniond &orientation,
                                       const Eigen::Vector3d &position_sigma,
                                       const Eigen::Vector3d &rotation_sigma);
};

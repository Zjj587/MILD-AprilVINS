#pragma once

#include <ceres/ceres.h>
#include <Eigen/Dense>

class TagPosePriorFactor : public ceres::SizedCostFunction<6, 7>
{
  public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    TagPosePriorFactor(const Eigen::Vector3d &position, const Eigen::Quaterniond &orientation,
                       const Eigen::Vector3d &position_sigma, const Eigen::Vector3d &rotation_sigma);

    bool Evaluate(double const *const *parameters, double *residuals,
                  double **jacobians) const override;

  private:
    Eigen::Vector3d position_;
    Eigen::Quaterniond orientation_;
    Eigen::Vector3d inverse_position_sigma_;
    Eigen::Vector3d inverse_rotation_sigma_;
};

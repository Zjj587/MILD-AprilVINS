#pragma once

#include <ceres/ceres.h>
#include <Eigen/Dense>

class TagRelativePositionFactor : public ceres::SizedCostFunction<3, 7, 7>
{
  public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    TagRelativePositionFactor(const Eigen::Vector3d &relative_position,
                              const Eigen::Vector3d &position_sigma);

    bool Evaluate(double const *const *parameters, double *residuals,
                  double **jacobians) const override;

  private:
    Eigen::Vector3d relative_position_;
    Eigen::Vector3d inverse_position_sigma_;
};

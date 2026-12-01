#pragma once

#include <ceres/ceres.h>
#include <Eigen/Dense>

class TagVelocityPriorFactor : public ceres::SizedCostFunction<3, 9>
{
  public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    TagVelocityPriorFactor(const Eigen::Vector3d &velocity,
                           const Eigen::Vector3d &velocity_sigma);

    bool Evaluate(double const *const *parameters, double *residuals,
                  double **jacobians) const override;

  private:
    Eigen::Vector3d velocity_;
    Eigen::Vector3d inverse_velocity_sigma_;
};

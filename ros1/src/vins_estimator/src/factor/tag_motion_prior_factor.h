#pragma once

#include <ceres/ceres.h>
#include <eigen3/Eigen/Dense>

class TagMotionPriorFactor : public ceres::SizedCostFunction<6, 7, 9, 7, 9>
{
  public:
    TagMotionPriorFactor(const Eigen::Vector3d &relative_position,
                         double dt,
                         const Eigen::Vector3d &position_sigma,
                         const Eigen::Vector3d &velocity_sigma);

    bool Evaluate(double const *const *parameters, double *residuals,
                  double **jacobians) const override;

  private:
    Eigen::Vector3d relative_position_;
    Eigen::Vector3d velocity_;
    Eigen::Vector3d inverse_position_sigma_;
    Eigen::Vector3d inverse_velocity_sigma_;
};

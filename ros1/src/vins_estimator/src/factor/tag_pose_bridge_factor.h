#pragma once

#include <ceres/ceres.h>
#include <Eigen/Dense>

class TagPoseBridgeFactor : public ceres::SizedCostFunction<3, 7, 7, 7>
{
  public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    TagPoseBridgeFactor(double beta, const Eigen::Vector3d &shape_offset,
                        const Eigen::Vector3d &position_sigma);

    bool Evaluate(double const *const *parameters, double *residuals,
                  double **jacobians) const override;

  private:
    double beta_;
    Eigen::Vector3d shape_offset_;
    Eigen::Vector3d inverse_position_sigma_;
};

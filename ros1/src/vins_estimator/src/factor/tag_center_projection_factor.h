#pragma once

#include <ceres/ceres.h>
#include <Eigen/Dense>

#include "../tag/tag_types.h"

// Parameter blocks are T_vio_body, T_body_camera, T_map_vio and T_map_tag.
// This factor constrains only the tag center bearing, so T_map_tag rotation is
// intentionally unobserved by this residual.
class TagCenterProjectionFactor : public ceres::SizedCostFunction<2, 7, 7, 7, 7>
{
  public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    TagCenterProjectionFactor(const TagObservation &observation, double angle_sigma_rad);

    bool Evaluate(double const *const *parameters, double *residuals,
                  double **jacobians) const override;

    double angularResidualRms(double const *const *parameters) const;

  private:
    Eigen::Vector3d observed_ray_ = Eigen::Vector3d::UnitZ();
    Eigen::Matrix<double, 2, 3> tangent_basis_ = Eigen::Matrix<double, 2, 3>::Zero();
    Eigen::Matrix2d sqrt_information_ = Eigen::Matrix2d::Identity();
};

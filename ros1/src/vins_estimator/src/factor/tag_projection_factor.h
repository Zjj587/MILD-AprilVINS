#pragma once

#include <array>
#include <ceres/ceres.h>
#include <Eigen/Dense>

#include "../tag/tag_types.h"

// Parameter blocks are T_vio_body, T_body_camera, T_map_vio and T_map_tag.
// All poses use [tx, ty, tz, qx, qy, qz, qw] and T_A_B maps B into A.
class TagProjectionFactor : public ceres::SizedCostFunction<8, 7, 7, 7, 7>
{
  public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    TagProjectionFactor(const TagObservation &observation, double tag_size);

    bool Evaluate(double const *const *parameters, double *residuals,
                  double **jacobians) const override;

    double angularResidualRms(double const *const *parameters) const;

  private:
    std::array<Eigen::Vector3d, 4> tag_corners_;
    std::array<Eigen::Vector3d, 4> observed_rays_;
    std::array<Eigen::Matrix<double, 2, 3>, 4> tangent_bases_;
    std::array<Eigen::Matrix2d, 4> sqrt_information_;
};

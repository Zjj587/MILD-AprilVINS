#include "tag_relative_position_factor.h"

#include <cmath>
#include <limits>

TagRelativePositionFactor::TagRelativePositionFactor(
    const Eigen::Vector3d &relative_position,
    const Eigen::Vector3d &position_sigma)
    : relative_position_(relative_position),
      inverse_position_sigma_(position_sigma.cwiseMax(
          Eigen::Vector3d::Constant(1e-6)).cwiseInverse())
{
}

bool TagRelativePositionFactor::Evaluate(double const *const *parameters,
                                         double *residuals,
                                         double **jacobians) const
{
    const Eigen::Vector3d p_i(parameters[0][0], parameters[0][1],
                              parameters[0][2]);
    const Eigen::Vector3d p_j(parameters[1][0], parameters[1][1],
                              parameters[1][2]);

    Eigen::Map<Eigen::Vector3d> residual(residuals);
    residual = inverse_position_sigma_.asDiagonal() *
               ((p_j - p_i) - relative_position_);

    if (jacobians)
    {
        const Eigen::Matrix3d info = inverse_position_sigma_.asDiagonal();
        if (jacobians[0])
        {
            Eigen::Map<Eigen::Matrix<double, 3, 7, Eigen::RowMajor>> J_i(
                jacobians[0]);
            J_i.setZero();
            J_i.block<3, 3>(0, 0) = -info;
        }
        if (jacobians[1])
        {
            Eigen::Map<Eigen::Matrix<double, 3, 7, Eigen::RowMajor>> J_j(
                jacobians[1]);
            J_j.setZero();
            J_j.block<3, 3>(0, 0) = info;
        }
    }
    return true;
}

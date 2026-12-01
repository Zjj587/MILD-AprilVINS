#include "tag_pose_bridge_factor.h"

#include <algorithm>

TagPoseBridgeFactor::TagPoseBridgeFactor(
    double beta, const Eigen::Vector3d &shape_offset,
    const Eigen::Vector3d &position_sigma)
    : beta_(std::max(0.0, std::min(1.0, beta))),
      shape_offset_(shape_offset),
      inverse_position_sigma_(position_sigma.cwiseMax(
          Eigen::Vector3d::Constant(1e-6)).cwiseInverse())
{
}

bool TagPoseBridgeFactor::Evaluate(double const *const *parameters,
                                   double *residuals,
                                   double **jacobians) const
{
    const Eigen::Vector3d p_left(parameters[0][0], parameters[0][1],
                                 parameters[0][2]);
    const Eigen::Vector3d p_mid(parameters[1][0], parameters[1][1],
                                parameters[1][2]);
    const Eigen::Vector3d p_right(parameters[2][0], parameters[2][1],
                                  parameters[2][2]);

    const double left_weight = 1.0 - beta_;
    const Eigen::Vector3d target =
        left_weight * p_left + beta_ * p_right + shape_offset_;
    const Eigen::Matrix3d info = inverse_position_sigma_.asDiagonal();

    Eigen::Map<Eigen::Vector3d> residual(residuals);
    residual = info * (p_mid - target);

    if (jacobians)
    {
        if (jacobians[0])
        {
            Eigen::Map<Eigen::Matrix<double, 3, 7, Eigen::RowMajor>> J_left(
                jacobians[0]);
            J_left.setZero();
            J_left.block<3, 3>(0, 0) = -left_weight * info;
        }
        if (jacobians[1])
        {
            Eigen::Map<Eigen::Matrix<double, 3, 7, Eigen::RowMajor>> J_mid(
                jacobians[1]);
            J_mid.setZero();
            J_mid.block<3, 3>(0, 0) = info;
        }
        if (jacobians[2])
        {
            Eigen::Map<Eigen::Matrix<double, 3, 7, Eigen::RowMajor>> J_right(
                jacobians[2]);
            J_right.setZero();
            J_right.block<3, 3>(0, 0) = -beta_ * info;
        }
    }
    return true;
}

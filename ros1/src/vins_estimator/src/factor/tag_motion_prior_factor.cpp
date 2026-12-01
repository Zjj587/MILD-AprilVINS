#include "tag_motion_prior_factor.h"

#include <algorithm>
#include <limits>

TagMotionPriorFactor::TagMotionPriorFactor(
    const Eigen::Vector3d &relative_position, double dt,
    const Eigen::Vector3d &position_sigma,
    const Eigen::Vector3d &velocity_sigma)
    : relative_position_(relative_position),
      velocity_(relative_position /
                std::max(dt, std::numeric_limits<double>::epsilon())),
      inverse_position_sigma_(position_sigma.cwiseMax(
          Eigen::Vector3d::Constant(1e-6)).cwiseInverse()),
      inverse_velocity_sigma_(velocity_sigma.cwiseMax(
          Eigen::Vector3d::Constant(1e-6)).cwiseInverse())
{
}

bool TagMotionPriorFactor::Evaluate(double const *const *parameters,
                                    double *residuals,
                                    double **jacobians) const
{
    const Eigen::Vector3d p_i(parameters[0][0], parameters[0][1],
                              parameters[0][2]);
    const Eigen::Vector3d v_i(parameters[1][0], parameters[1][1],
                              parameters[1][2]);
    const Eigen::Vector3d p_j(parameters[2][0], parameters[2][1],
                              parameters[2][2]);
    const Eigen::Vector3d v_j(parameters[3][0], parameters[3][1],
                              parameters[3][2]);

    const Eigen::Matrix3d position_info =
        inverse_position_sigma_.asDiagonal();
    const Eigen::Matrix3d velocity_info =
        inverse_velocity_sigma_.asDiagonal();

    Eigen::Map<Eigen::Matrix<double, 6, 1>> residual(residuals);
    residual.head<3>() =
        position_info * ((p_j - p_i) - relative_position_);
    residual.tail<3>() =
        velocity_info * (0.5 * (v_i + v_j) - velocity_);

    if (jacobians)
    {
        if (jacobians[0])
        {
            Eigen::Map<Eigen::Matrix<double, 6, 7, Eigen::RowMajor>> J_pose_i(
                jacobians[0]);
            J_pose_i.setZero();
            J_pose_i.block<3, 3>(0, 0) = -position_info;
        }
        if (jacobians[1])
        {
            Eigen::Map<Eigen::Matrix<double, 6, 9, Eigen::RowMajor>> J_speed_i(
                jacobians[1]);
            J_speed_i.setZero();
            J_speed_i.block<3, 3>(3, 0) = 0.5 * velocity_info;
        }
        if (jacobians[2])
        {
            Eigen::Map<Eigen::Matrix<double, 6, 7, Eigen::RowMajor>> J_pose_j(
                jacobians[2]);
            J_pose_j.setZero();
            J_pose_j.block<3, 3>(0, 0) = position_info;
        }
        if (jacobians[3])
        {
            Eigen::Map<Eigen::Matrix<double, 6, 9, Eigen::RowMajor>> J_speed_j(
                jacobians[3]);
            J_speed_j.setZero();
            J_speed_j.block<3, 3>(3, 0) = 0.5 * velocity_info;
        }
    }
    return true;
}

#include "tag_fusion_correction_factor.h"

#include <algorithm>

TagFusionPositionFactor::TagFusionPositionFactor(
    const Eigen::Vector3d &target_position,
    const Eigen::Vector3d &position_sigma)
    : target_position_(target_position),
      inverse_position_sigma_(position_sigma.cwiseMax(
          Eigen::Vector3d::Constant(1e-6)).cwiseInverse())
{
}

bool TagFusionPositionFactor::Evaluate(double const *const *parameters,
                                       double *residuals,
                                       double **jacobians) const
{
    const Eigen::Vector3d position(parameters[0][0], parameters[0][1],
                                   parameters[0][2]);
    const Eigen::Vector3d correction(parameters[1][0], parameters[1][1],
                                     parameters[1][2]);
    const Eigen::Matrix3d info = inverse_position_sigma_.asDiagonal();

    Eigen::Map<Eigen::Vector3d> residual(residuals);
    residual = info * (position + correction - target_position_);

    if (jacobians)
    {
        if (jacobians[0])
        {
            Eigen::Map<Eigen::Matrix<double, 3, 7, Eigen::RowMajor>> J_pose(
                jacobians[0]);
            // The VIO pose is a reference here; tag gradients update correction.
            J_pose.setZero();
        }
        if (jacobians[1])
        {
            Eigen::Map<Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>
                J_correction(jacobians[1]);
            J_correction = info;
        }
    }
    return true;
}

TagCorrectionPriorFactor::TagCorrectionPriorFactor(
    const Eigen::Vector3d &position_sigma)
    : inverse_position_sigma_(position_sigma.cwiseMax(
          Eigen::Vector3d::Constant(1e-6)).cwiseInverse())
{
}

bool TagCorrectionPriorFactor::Evaluate(double const *const *parameters,
                                        double *residuals,
                                        double **jacobians) const
{
    const Eigen::Vector3d correction(parameters[0][0], parameters[0][1],
                                     parameters[0][2]);
    const Eigen::Matrix3d info = inverse_position_sigma_.asDiagonal();

    Eigen::Map<Eigen::Vector3d> residual(residuals);
    residual = info * correction;

    if (jacobians && jacobians[0])
    {
        Eigen::Map<Eigen::Matrix<double, 3, 3, Eigen::RowMajor>> J(
            jacobians[0]);
        J = info;
    }
    return true;
}

TagCorrectionSmoothFactor::TagCorrectionSmoothFactor(
    const Eigen::Vector3d &position_sigma)
    : inverse_position_sigma_(position_sigma.cwiseMax(
          Eigen::Vector3d::Constant(1e-6)).cwiseInverse())
{
}

bool TagCorrectionSmoothFactor::Evaluate(double const *const *parameters,
                                         double *residuals,
                                         double **jacobians) const
{
    const Eigen::Vector3d correction_i(parameters[0][0], parameters[0][1],
                                       parameters[0][2]);
    const Eigen::Vector3d correction_j(parameters[1][0], parameters[1][1],
                                       parameters[1][2]);
    const Eigen::Matrix3d info = inverse_position_sigma_.asDiagonal();

    Eigen::Map<Eigen::Vector3d> residual(residuals);
    residual = info * (correction_j - correction_i);

    if (jacobians)
    {
        if (jacobians[0])
        {
            Eigen::Map<Eigen::Matrix<double, 3, 3, Eigen::RowMajor>> J_i(
                jacobians[0]);
            J_i = -info;
        }
        if (jacobians[1])
        {
            Eigen::Map<Eigen::Matrix<double, 3, 3, Eigen::RowMajor>> J_j(
                jacobians[1]);
            J_j = info;
        }
    }
    return true;
}

TagCorrectionMotionFactor::TagCorrectionMotionFactor(
    double dt, const Eigen::Vector3d &position_sigma,
    const Eigen::Vector3d &velocity_sigma)
    : dt_(std::max(0.0, dt)),
      inverse_position_sigma_(position_sigma.cwiseMax(
          Eigen::Vector3d::Constant(1e-6)).cwiseInverse()),
      inverse_velocity_sigma_(velocity_sigma.cwiseMax(
          Eigen::Vector3d::Constant(1e-6)).cwiseInverse())
{
}

bool TagCorrectionMotionFactor::Evaluate(double const *const *parameters,
                                         double *residuals,
                                         double **jacobians) const
{
    const Eigen::Vector3d correction_i(parameters[0][0], parameters[0][1],
                                       parameters[0][2]);
    const Eigen::Vector3d velocity_i(parameters[1][0], parameters[1][1],
                                     parameters[1][2]);
    const Eigen::Vector3d correction_j(parameters[2][0], parameters[2][1],
                                       parameters[2][2]);
    const Eigen::Vector3d velocity_j(parameters[3][0], parameters[3][1],
                                     parameters[3][2]);
    const Eigen::Matrix3d position_info = inverse_position_sigma_.asDiagonal();
    const Eigen::Matrix3d velocity_info = inverse_velocity_sigma_.asDiagonal();

    Eigen::Map<Eigen::Matrix<double, 6, 1>> residual(residuals);
    residual.head<3>() =
        position_info *
        (correction_j - correction_i - 0.5 * dt_ * (velocity_i + velocity_j));
    residual.tail<3>() = velocity_info * (velocity_j - velocity_i);

    if (jacobians)
    {
        if (jacobians[0])
        {
            Eigen::Map<Eigen::Matrix<double, 6, 3, Eigen::RowMajor>> J(
                jacobians[0]);
            J.setZero();
            J.block<3, 3>(0, 0) = -position_info;
        }
        if (jacobians[1])
        {
            Eigen::Map<Eigen::Matrix<double, 6, 3, Eigen::RowMajor>> J(
                jacobians[1]);
            J.setZero();
            J.block<3, 3>(0, 0) = -0.5 * dt_ * position_info;
            J.block<3, 3>(3, 0) = -velocity_info;
        }
        if (jacobians[2])
        {
            Eigen::Map<Eigen::Matrix<double, 6, 3, Eigen::RowMajor>> J(
                jacobians[2]);
            J.setZero();
            J.block<3, 3>(0, 0) = position_info;
        }
        if (jacobians[3])
        {
            Eigen::Map<Eigen::Matrix<double, 6, 3, Eigen::RowMajor>> J(
                jacobians[3]);
            J.setZero();
            J.block<3, 3>(0, 0) = -0.5 * dt_ * position_info;
            J.block<3, 3>(3, 0) = velocity_info;
        }
    }
    return true;
}

TagFusionMapPositionFactor::TagFusionMapPositionFactor(
    const Eigen::Vector3d &target_position,
    const Eigen::Vector3d &position_sigma)
    : target_position_(target_position),
      inverse_position_sigma_(position_sigma.cwiseMax(
          Eigen::Vector3d::Constant(1e-6)).cwiseInverse())
{
}

bool TagFusionMapPositionFactor::Evaluate(double const *const *parameters,
                                          double *residuals,
                                          double **jacobians) const
{
    const Eigen::Vector3d position(parameters[0][0], parameters[0][1],
                                   parameters[0][2]);
    const Eigen::Matrix3d info = inverse_position_sigma_.asDiagonal();

    Eigen::Map<Eigen::Vector3d> residual(residuals);
    residual = info * (position - target_position_);

    if (jacobians && jacobians[0])
    {
        Eigen::Map<Eigen::Matrix<double, 3, 3, Eigen::RowMajor>> J(
            jacobians[0]);
        J = info;
    }
    return true;
}

TagFusionMapRelativePositionFactor::TagFusionMapRelativePositionFactor(
    const Eigen::Vector3d &relative_position,
    const Eigen::Vector3d &position_sigma)
    : relative_position_(relative_position),
      inverse_position_sigma_(position_sigma.cwiseMax(
          Eigen::Vector3d::Constant(1e-6)).cwiseInverse())
{
}

bool TagFusionMapRelativePositionFactor::Evaluate(
    double const *const *parameters, double *residuals,
    double **jacobians) const
{
    const Eigen::Vector3d position_i(parameters[0][0], parameters[0][1],
                                     parameters[0][2]);
    const Eigen::Vector3d position_j(parameters[1][0], parameters[1][1],
                                     parameters[1][2]);
    const Eigen::Matrix3d info = inverse_position_sigma_.asDiagonal();

    Eigen::Map<Eigen::Vector3d> residual(residuals);
    residual = info * (position_j - position_i - relative_position_);

    if (jacobians)
    {
        if (jacobians[0])
        {
            Eigen::Map<Eigen::Matrix<double, 3, 3, Eigen::RowMajor>> J_i(
                jacobians[0]);
            J_i = -info;
        }
        if (jacobians[1])
        {
            Eigen::Map<Eigen::Matrix<double, 3, 3, Eigen::RowMajor>> J_j(
                jacobians[1]);
            J_j = info;
        }
    }
    return true;
}

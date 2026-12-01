#include "tag_pose_prior_factor.h"

#include <algorithm>
#include <cmath>

#include "../utility/utility.h"

namespace
{
Eigen::Vector3d quaternionLog(Eigen::Quaterniond q)
{
    q.normalize();
    if (q.w() < 0.0)
        q.coeffs() *= -1.0;
    const double vector_norm = q.vec().norm();
    if (vector_norm < 1e-10)
        return 2.0 * q.vec();
    const double angle = 2.0 * std::atan2(vector_norm, std::max(0.0, q.w()));
    return angle * q.vec() / vector_norm;
}

Eigen::Matrix3d rightJacobianInverse(const Eigen::Vector3d &phi)
{
    const double theta = phi.norm();
    const Eigen::Matrix3d skew = Utility::skewSymmetric(phi);
    if (theta < 1e-5)
        return Eigen::Matrix3d::Identity() + 0.5 * skew + (1.0 / 12.0) * skew * skew;
    const double coefficient = 1.0 / (theta * theta) -
                               (1.0 + std::cos(theta)) / (2.0 * theta * std::sin(theta));
    return Eigen::Matrix3d::Identity() + 0.5 * skew + coefficient * skew * skew;
}
} // namespace

TagPosePriorFactor::TagPosePriorFactor(const Eigen::Vector3d &position,
                                       const Eigen::Quaterniond &orientation,
                                       const Eigen::Vector3d &position_sigma,
                                       const Eigen::Vector3d &rotation_sigma)
    : position_(position), orientation_(orientation.normalized()),
      inverse_position_sigma_(position_sigma.cwiseInverse()),
      inverse_rotation_sigma_(rotation_sigma.cwiseInverse())
{
}

bool TagPosePriorFactor::Evaluate(double const *const *parameters, double *residuals,
                                  double **jacobians) const
{
    const Eigen::Vector3d p(parameters[0][0], parameters[0][1], parameters[0][2]);
    const Eigen::Quaterniond q(parameters[0][6], parameters[0][3], parameters[0][4], parameters[0][5]);
    const Eigen::Vector3d phi = quaternionLog(orientation_.conjugate() * q.normalized());

    Eigen::Map<Eigen::Matrix<double, 6, 1>> residual(residuals);
    residual.head<3>() = inverse_position_sigma_.asDiagonal() * (p - position_);
    residual.tail<3>() = inverse_rotation_sigma_.asDiagonal() * phi;

    if (jacobians && jacobians[0])
    {
        Eigen::Map<Eigen::Matrix<double, 6, 7, Eigen::RowMajor>> J(jacobians[0]);
        J.setZero();
        J.block<3, 3>(0, 0) = inverse_position_sigma_.asDiagonal();
        J.block<3, 3>(3, 3) = inverse_rotation_sigma_.asDiagonal() * rightJacobianInverse(phi);
    }
    return true;
}

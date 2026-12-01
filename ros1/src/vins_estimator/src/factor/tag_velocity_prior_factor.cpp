#include "tag_velocity_prior_factor.h"

TagVelocityPriorFactor::TagVelocityPriorFactor(
    const Eigen::Vector3d &velocity, const Eigen::Vector3d &velocity_sigma)
    : velocity_(velocity),
      inverse_velocity_sigma_(velocity_sigma.cwiseMax(
          Eigen::Vector3d::Constant(1e-6)).cwiseInverse())
{
}

bool TagVelocityPriorFactor::Evaluate(double const *const *parameters,
                                      double *residuals,
                                      double **jacobians) const
{
    const Eigen::Vector3d velocity(parameters[0][0], parameters[0][1],
                                   parameters[0][2]);

    const Eigen::Matrix3d info = inverse_velocity_sigma_.asDiagonal();
    Eigen::Map<Eigen::Vector3d> residual(residuals);
    residual = info * (velocity - velocity_);

    if (jacobians && jacobians[0])
    {
        Eigen::Map<Eigen::Matrix<double, 3, 9, Eigen::RowMajor>> J(
            jacobians[0]);
        J.setZero();
        J.block<3, 3>(0, 0) = info;
    }
    return true;
}

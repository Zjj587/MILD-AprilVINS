#include "tag_center_projection_factor.h"

#include <algorithm>
#include <cmath>

#include "../utility/utility.h"

namespace
{
Eigen::Vector3d position(const double *pose)
{
    return Eigen::Vector3d(pose[0], pose[1], pose[2]);
}

Eigen::Quaterniond orientation(const double *pose)
{
    return Eigen::Quaterniond(pose[6], pose[3], pose[4], pose[5]).normalized();
}

Eigen::Matrix<double, 2, 3> tangentBasis(const Eigen::Vector3d &input_ray)
{
    const Eigen::Vector3d ray = input_ray.normalized();
    const Eigen::Vector3d reference = std::abs(ray.z()) < 0.9 ? Eigen::Vector3d::UnitZ()
                                                             : Eigen::Vector3d::UnitX();
    const Eigen::Vector3d b1 = (reference - ray * ray.dot(reference)).normalized();
    Eigen::Matrix<double, 2, 3> basis;
    basis.row(0) = b1.transpose();
    basis.row(1) = ray.cross(b1).normalized().transpose();
    return basis;
}
} // namespace

TagCenterProjectionFactor::TagCenterProjectionFactor(const TagObservation &observation,
                                                     double angle_sigma_rad)
{
    Eigen::Vector3d ray_sum = Eigen::Vector3d::Zero();
    for (const Eigen::Vector3d &ray : observation.rays)
        ray_sum += ray.normalized();
    if (ray_sum.norm() > 1e-9)
        observed_ray_ = ray_sum.normalized();
    tangent_basis_ = tangentBasis(observed_ray_);
    const double sigma = std::max(angle_sigma_rad, 1e-6);
    sqrt_information_ = Eigen::Matrix2d::Identity() / sigma;
}

bool TagCenterProjectionFactor::Evaluate(double const *const *parameters,
                                         double *residuals,
                                         double **jacobians) const
{
    const Eigen::Vector3d p_vb = position(parameters[0]);
    const Eigen::Matrix3d R_vb = orientation(parameters[0]).toRotationMatrix();
    const Eigen::Vector3d p_bc = position(parameters[1]);
    const Eigen::Matrix3d R_bc = orientation(parameters[1]).toRotationMatrix();
    const Eigen::Vector3d p_mv = position(parameters[2]);
    const Eigen::Matrix3d R_mv = orientation(parameters[2]).toRotationMatrix();
    const Eigen::Vector3d p_mt = position(parameters[3]);

    const Eigen::Vector3d p_v = R_mv.transpose() * (p_mt - p_mv);
    const Eigen::Vector3d p_b = R_vb.transpose() * (p_v - p_vb);
    const Eigen::Vector3d p_c = R_bc.transpose() * (p_b - p_bc);
    const double norm = p_c.norm();
    if (!std::isfinite(norm) || norm < 1e-9)
        return false;

    const Eigen::Vector3d predicted_ray = p_c / norm;
    const Eigen::Matrix3d normalize_jacobian =
        (Eigen::Matrix3d::Identity() - predicted_ray * predicted_ray.transpose()) / norm;
    const Eigen::Matrix<double, 2, 3> reduce =
        sqrt_information_ * tangent_basis_ * normalize_jacobian;

    Eigen::Map<Eigen::Vector2d> residual(residuals);
    residual = sqrt_information_ * tangent_basis_ * (predicted_ray - observed_ray_);

    if (jacobians)
    {
        Eigen::Matrix<double, 2, 6> J_pose = Eigen::Matrix<double, 2, 6>::Zero();
        Eigen::Matrix<double, 2, 6> J_extrinsic = Eigen::Matrix<double, 2, 6>::Zero();
        Eigen::Matrix<double, 2, 6> J_map_vio = Eigen::Matrix<double, 2, 6>::Zero();
        Eigen::Matrix<double, 2, 6> J_tag = Eigen::Matrix<double, 2, 6>::Zero();

        J_pose.block<2, 3>(0, 0) = reduce * (-R_bc.transpose() * R_vb.transpose());
        J_pose.block<2, 3>(0, 3) = reduce * R_bc.transpose() * Utility::skewSymmetric(p_b);

        J_extrinsic.block<2, 3>(0, 0) = reduce * (-R_bc.transpose());
        J_extrinsic.block<2, 3>(0, 3) = reduce * Utility::skewSymmetric(p_c);

        J_map_vio.block<2, 3>(0, 0) =
            reduce * (-R_bc.transpose() * R_vb.transpose() * R_mv.transpose());
        J_map_vio.block<2, 3>(0, 3) =
            reduce * R_bc.transpose() * R_vb.transpose() * Utility::skewSymmetric(p_v);

        J_tag.block<2, 3>(0, 0) =
            reduce * R_bc.transpose() * R_vb.transpose() * R_mv.transpose();

        const Eigen::Matrix<double, 2, 6> local_jacobians[] =
            {J_pose, J_extrinsic, J_map_vio, J_tag};
        for (int block = 0; block < 4; ++block)
        {
            if (!jacobians[block])
                continue;
            Eigen::Map<Eigen::Matrix<double, 2, 7, Eigen::RowMajor>> J(jacobians[block]);
            J.leftCols<6>() = local_jacobians[block];
            J.rightCols<1>().setZero();
        }
    }
    return true;
}

double TagCenterProjectionFactor::angularResidualRms(double const *const *parameters) const
{
    const Eigen::Vector3d p_vb = position(parameters[0]);
    const Eigen::Matrix3d R_vb = orientation(parameters[0]).toRotationMatrix();
    const Eigen::Vector3d p_bc = position(parameters[1]);
    const Eigen::Matrix3d R_bc = orientation(parameters[1]).toRotationMatrix();
    const Eigen::Vector3d p_mv = position(parameters[2]);
    const Eigen::Matrix3d R_mv = orientation(parameters[2]).toRotationMatrix();
    const Eigen::Vector3d p_mt = position(parameters[3]);

    const Eigen::Vector3d p_v = R_mv.transpose() * (p_mt - p_mv);
    const Eigen::Vector3d p_b = R_vb.transpose() * (p_v - p_vb);
    const Eigen::Vector3d p_c = R_bc.transpose() * (p_b - p_bc);
    if (p_c.norm() < 1e-9)
        return M_PI;
    const double cosine = std::max(-1.0, std::min(1.0, p_c.normalized().dot(observed_ray_)));
    return std::acos(cosine);
}

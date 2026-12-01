#include "tag_projection_factor.h"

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
} // namespace

TagProjectionFactor::TagProjectionFactor(const TagObservation &observation, double tag_size)
    : observed_rays_(observation.rays), tangent_bases_(observation.tangent_bases),
      sqrt_information_(observation.sqrt_information)
{
    const double h = tag_size * 0.5;
    // Keep this list synchronized with the tag-map converter and detector adapter
    // corner convention. The current smoke-selected route uses OpenCV-native order.
    tag_corners_[0] = Eigen::Vector3d(-h, h, 0.0);
    tag_corners_[1] = Eigen::Vector3d(h, h, 0.0);
    tag_corners_[2] = Eigen::Vector3d(h, -h, 0.0);
    tag_corners_[3] = Eigen::Vector3d(-h, -h, 0.0);
}

bool TagProjectionFactor::Evaluate(double const *const *parameters, double *residuals,
                                   double **jacobians) const
{
    const Eigen::Vector3d p_vb = position(parameters[0]);
    const Eigen::Matrix3d R_vb = orientation(parameters[0]).toRotationMatrix();
    const Eigen::Vector3d p_bc = position(parameters[1]);
    const Eigen::Matrix3d R_bc = orientation(parameters[1]).toRotationMatrix();
    const Eigen::Vector3d p_mv = position(parameters[2]);
    const Eigen::Matrix3d R_mv = orientation(parameters[2]).toRotationMatrix();
    const Eigen::Vector3d p_mt = position(parameters[3]);
    const Eigen::Matrix3d R_mt = orientation(parameters[3]).toRotationMatrix();

    Eigen::Map<Eigen::Matrix<double, 8, 1>> residual(residuals);
    residual.setZero();

    Eigen::Matrix<double, 8, 6> J_pose = Eigen::Matrix<double, 8, 6>::Zero();
    Eigen::Matrix<double, 8, 6> J_extrinsic = Eigen::Matrix<double, 8, 6>::Zero();
    Eigen::Matrix<double, 8, 6> J_map_vio = Eigen::Matrix<double, 8, 6>::Zero();
    Eigen::Matrix<double, 8, 6> J_tag = Eigen::Matrix<double, 8, 6>::Zero();

    for (int corner = 0; corner < 4; ++corner)
    {
        const Eigen::Vector3d p_m = R_mt * tag_corners_[corner] + p_mt;
        const Eigen::Vector3d p_v = R_mv.transpose() * (p_m - p_mv);
        const Eigen::Vector3d p_b = R_vb.transpose() * (p_v - p_vb);
        const Eigen::Vector3d p_c = R_bc.transpose() * (p_b - p_bc);
        const double norm = p_c.norm();
        if (!std::isfinite(norm) || norm < 1e-9)
            return false;

        const Eigen::Vector3d predicted_ray = p_c / norm;
        const Eigen::Matrix3d normalize_jacobian =
            (Eigen::Matrix3d::Identity() - predicted_ray * predicted_ray.transpose()) / norm;
        const Eigen::Matrix<double, 2, 3> reduce =
            sqrt_information_[corner] * tangent_bases_[corner] * normalize_jacobian;

        residual.segment<2>(2 * corner) = sqrt_information_[corner] * tangent_bases_[corner] *
                                           (predicted_ray - observed_rays_[corner]);

        J_pose.block<2, 3>(2 * corner, 0) = reduce * (-R_bc.transpose() * R_vb.transpose());
        J_pose.block<2, 3>(2 * corner, 3) = reduce * R_bc.transpose() * Utility::skewSymmetric(p_b);

        J_extrinsic.block<2, 3>(2 * corner, 0) = reduce * (-R_bc.transpose());
        J_extrinsic.block<2, 3>(2 * corner, 3) = reduce * Utility::skewSymmetric(p_c);

        J_map_vio.block<2, 3>(2 * corner, 0) =
            reduce * (-R_bc.transpose() * R_vb.transpose() * R_mv.transpose());
        J_map_vio.block<2, 3>(2 * corner, 3) =
            reduce * R_bc.transpose() * R_vb.transpose() * Utility::skewSymmetric(p_v);

        J_tag.block<2, 3>(2 * corner, 0) =
            reduce * R_bc.transpose() * R_vb.transpose() * R_mv.transpose();
        J_tag.block<2, 3>(2 * corner, 3) =
            reduce * R_bc.transpose() * R_vb.transpose() * R_mv.transpose() *
            (-R_mt * Utility::skewSymmetric(tag_corners_[corner]));
    }

    if (jacobians)
    {
        const Eigen::Matrix<double, 8, 6> local_jacobians[] = {J_pose, J_extrinsic, J_map_vio, J_tag};
        for (int block = 0; block < 4; ++block)
        {
            if (!jacobians[block])
                continue;
            Eigen::Map<Eigen::Matrix<double, 8, 7, Eigen::RowMajor>> J(jacobians[block]);
            J.leftCols<6>() = local_jacobians[block];
            J.rightCols<1>().setZero();
        }
    }
    return true;
}

double TagProjectionFactor::angularResidualRms(double const *const *parameters) const
{
    const Eigen::Vector3d p_vb = position(parameters[0]);
    const Eigen::Matrix3d R_vb = orientation(parameters[0]).toRotationMatrix();
    const Eigen::Vector3d p_bc = position(parameters[1]);
    const Eigen::Matrix3d R_bc = orientation(parameters[1]).toRotationMatrix();
    const Eigen::Vector3d p_mv = position(parameters[2]);
    const Eigen::Matrix3d R_mv = orientation(parameters[2]).toRotationMatrix();
    const Eigen::Vector3d p_mt = position(parameters[3]);
    const Eigen::Matrix3d R_mt = orientation(parameters[3]).toRotationMatrix();

    double squared_sum = 0.0;
    for (int corner = 0; corner < 4; ++corner)
    {
        const Eigen::Vector3d p_m = R_mt * tag_corners_[corner] + p_mt;
        const Eigen::Vector3d p_v = R_mv.transpose() * (p_m - p_mv);
        const Eigen::Vector3d p_b = R_vb.transpose() * (p_v - p_vb);
        const Eigen::Vector3d p_c = R_bc.transpose() * (p_b - p_bc);
        if (p_c.norm() < 1e-9)
            return M_PI;
        const double cosine = std::max(-1.0, std::min(1.0, p_c.normalized().dot(observed_rays_[corner])));
        const double angle = std::acos(cosine);
        squared_sum += angle * angle;
    }
    return std::sqrt(squared_sum / 4.0);
}

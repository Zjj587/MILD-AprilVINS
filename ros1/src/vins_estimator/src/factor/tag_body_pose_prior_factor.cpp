#include "tag_body_pose_prior_factor.h"

#include <algorithm>
#include <cmath>

namespace
{
Eigen::Vector3d posePosition(const double *pose)
{
    return Eigen::Vector3d(pose[0], pose[1], pose[2]);
}

Eigen::Quaterniond poseOrientation(const double *pose)
{
    return Eigen::Quaterniond(pose[6], pose[3], pose[4], pose[5]).normalized();
}

Eigen::Vector3d safeInverseSigma(const Eigen::Vector3d &sigma)
{
    Eigen::Vector3d clamped = sigma;
    for (int i = 0; i < 3; ++i)
        clamped[i] = std::max(clamped[i], 1e-9);
    return clamped.cwiseInverse();
}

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

class TagBodyPosePriorFunctor
{
  public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    TagBodyPosePriorFunctor(const Eigen::Vector3d &position,
                            const Eigen::Quaterniond &orientation,
                            const Eigen::Vector3d &position_sigma,
                            const Eigen::Vector3d &rotation_sigma)
        : position_(position), orientation_(orientation.normalized()),
          inverse_position_sigma_(safeInverseSigma(position_sigma)),
          inverse_rotation_sigma_(safeInverseSigma(rotation_sigma))
    {
    }

    bool operator()(const double *const body_pose, const double *const map_to_vio,
                    double *residuals) const
    {
        const Eigen::Vector3d p_vb = posePosition(body_pose);
        const Eigen::Quaterniond q_vb = poseOrientation(body_pose);
        const Eigen::Vector3d p_mv = posePosition(map_to_vio);
        const Eigen::Quaterniond q_mv = poseOrientation(map_to_vio);

        const Eigen::Vector3d predicted_position = p_mv + q_mv * p_vb;
        const Eigen::Quaterniond predicted_orientation = (q_mv * q_vb).normalized();
        const Eigen::Vector3d rotation_error =
            quaternionLog(orientation_.conjugate() * predicted_orientation);

        Eigen::Map<Eigen::Matrix<double, 6, 1>> residual(residuals);
        residual.head<3>() = inverse_position_sigma_.asDiagonal() *
                             (predicted_position - position_);
        residual.tail<3>() = inverse_rotation_sigma_.asDiagonal() * rotation_error;
        return true;
    }

  private:
    Eigen::Vector3d position_;
    Eigen::Quaterniond orientation_;
    Eigen::Vector3d inverse_position_sigma_;
    Eigen::Vector3d inverse_rotation_sigma_;
};
} // namespace

ceres::CostFunction *TagBodyPosePriorFactor::Create(
    const Eigen::Vector3d &position, const Eigen::Quaterniond &orientation,
    const Eigen::Vector3d &position_sigma, const Eigen::Vector3d &rotation_sigma)
{
    return new ceres::NumericDiffCostFunction<TagBodyPosePriorFunctor, ceres::CENTRAL,
                                               6, 7, 7>(
        new TagBodyPosePriorFunctor(position, orientation, position_sigma, rotation_sigma));
}

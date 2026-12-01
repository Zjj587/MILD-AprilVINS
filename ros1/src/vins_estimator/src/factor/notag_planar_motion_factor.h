#pragma once

#include <algorithm>
#include <ceres/ceres.h>
#include <ceres/rotation.h>
#include <eigen3/Eigen/Dense>

class NoTagPlanarMotionFactor
{
public:
    NoTagPlanarMotionFactor(double z_sigma, double up_sigma)
        : z_weight_(1.0 / std::max(1e-6, z_sigma)),
          up_weight_(1.0 / std::max(1e-6, up_sigma))
    {
    }

    template <typename T>
    bool operator()(const T *const pose_ref,
                    const T *const pose_i,
                    T *residuals) const
    {
        residuals[0] = T(z_weight_) * (pose_i[2] - pose_ref[2]);

        const T q_ref[4] = {pose_ref[6], pose_ref[3], pose_ref[4], pose_ref[5]};
        const T q_i[4] = {pose_i[6], pose_i[3], pose_i[4], pose_i[5]};
        const T body_up[3] = {T(0), T(0), T(1)};
        T up_ref[3];
        T up_i[3];
        ceres::QuaternionRotatePoint(q_ref, body_up, up_ref);
        ceres::QuaternionRotatePoint(q_i, body_up, up_i);

        residuals[1] = T(up_weight_) * (up_i[0] - up_ref[0]);
        residuals[2] = T(up_weight_) * (up_i[1] - up_ref[1]);
        residuals[3] = T(up_weight_) * (up_i[2] - up_ref[2]);
        return true;
    }

    static ceres::CostFunction *Create(double z_sigma, double up_sigma)
    {
        return new ceres::AutoDiffCostFunction<NoTagPlanarMotionFactor, 4, 7, 7>(
            new NoTagPlanarMotionFactor(z_sigma, up_sigma));
    }

private:
    double z_weight_;
    double up_weight_;
};

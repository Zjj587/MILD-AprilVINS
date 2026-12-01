#include <array>
#include <cmath>
#include <memory>
#include <gtest/gtest.h>

#include "../src/factor/tag_body_pose_prior_factor.h"
#include "../src/factor/tag_center_projection_factor.h"
#include "../src/factor/tag_pose_prior_factor.h"
#include "../src/factor/tag_projection_factor.h"
#include "../src/utility/utility.h"

namespace
{
void setPose(double *pose, const Eigen::Vector3d &position, const Eigen::Quaterniond &orientation)
{
    pose[0] = position.x();
    pose[1] = position.y();
    pose[2] = position.z();
    pose[3] = orientation.x();
    pose[4] = orientation.y();
    pose[5] = orientation.z();
    pose[6] = orientation.w();
}

void plus(const double *pose, const Eigen::Matrix<double, 6, 1> &delta, double *result)
{
    Eigen::Map<const Eigen::Vector3d> p(pose);
    Eigen::Quaterniond q(pose[6], pose[3], pose[4], pose[5]);
    Eigen::Map<Eigen::Vector3d> mapped_position(result);
    mapped_position = p + delta.head<3>();
    q = (q * Utility::deltaQ(delta.tail<3>())).normalized();
    result[3] = q.x();
    result[4] = q.y();
    result[5] = q.z();
    result[6] = q.w();
}

Eigen::Matrix<double, 2, 3> tangent(const Eigen::Vector3d &input)
{
    const Eigen::Vector3d ray = input.normalized();
    const Eigen::Vector3d reference = std::abs(ray.z()) < 0.9 ? Eigen::Vector3d::UnitZ()
                                                             : Eigen::Vector3d::UnitX();
    const Eigen::Vector3d b1 = (reference - ray * ray.dot(reference)).normalized();
    Eigen::Matrix<double, 2, 3> result;
    result.row(0) = b1.transpose();
    result.row(1) = ray.cross(b1).normalized().transpose();
    return result;
}
} // namespace

TEST(TagProjectionFactor, AnalyticJacobiansMatchLocalFiniteDifferences)
{
    double poses[4][7];
    setPose(poses[0], {0.2, -0.1, 0.05},
            Eigen::Quaterniond(Eigen::AngleAxisd(0.08, Eigen::Vector3d(0.2, 0.7, -0.1).normalized())));
    setPose(poses[1], {0.04, -0.01, 0.02},
            Eigen::Quaterniond(Eigen::AngleAxisd(-0.03, Eigen::Vector3d::UnitY())));
    setPose(poses[2], {1.0, 0.4, -0.2},
            Eigen::Quaterniond(Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitZ())));
    setPose(poses[3], {2.0, 0.3, 2.5},
            Eigen::Quaterniond(Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitX())));

    TagObservation observation;
    const double size = 0.18;
    const double h = size * 0.5;
    const Eigen::Vector3d tag_points[4] = {{-h, h, 0.0}, {h, h, 0.0},
                                           {h, -h, 0.0}, {-h, -h, 0.0}};
    const Eigen::Vector3d p_vb(poses[0][0], poses[0][1], poses[0][2]);
    const Eigen::Quaterniond q_vb(poses[0][6], poses[0][3], poses[0][4], poses[0][5]);
    const Eigen::Vector3d p_bc(poses[1][0], poses[1][1], poses[1][2]);
    const Eigen::Quaterniond q_bc(poses[1][6], poses[1][3], poses[1][4], poses[1][5]);
    const Eigen::Vector3d p_mv(poses[2][0], poses[2][1], poses[2][2]);
    const Eigen::Quaterniond q_mv(poses[2][6], poses[2][3], poses[2][4], poses[2][5]);
    const Eigen::Vector3d p_mt(poses[3][0], poses[3][1], poses[3][2]);
    const Eigen::Quaterniond q_mt(poses[3][6], poses[3][3], poses[3][4], poses[3][5]);
    for (int i = 0; i < 4; ++i)
    {
        const Eigen::Vector3d p_m = q_mt * tag_points[i] + p_mt;
        const Eigen::Vector3d p_v = q_mv.inverse() * (p_m - p_mv);
        const Eigen::Vector3d p_b = q_vb.inverse() * (p_v - p_vb);
        const Eigen::Vector3d p_c = q_bc.inverse() * (p_b - p_bc);
        observation.rays[i] = p_c.normalized();
        observation.tangent_bases[i] = tangent(observation.rays[i]);
        observation.sqrt_information[i] = Eigen::Matrix2d::Identity() * 200.0;
    }

    TagProjectionFactor factor(observation, size);
    const double *parameters[4] = {poses[0], poses[1], poses[2], poses[3]};
    double residuals[8];
    double jacobian_storage[4][8 * 7];
    double *jacobians[4] = {jacobian_storage[0], jacobian_storage[1],
                            jacobian_storage[2], jacobian_storage[3]};
    ASSERT_TRUE(factor.Evaluate(parameters, residuals, jacobians));
    EXPECT_LT((Eigen::Map<Eigen::Matrix<double, 8, 1>>(residuals).norm()), 1e-10);

    constexpr double epsilon = 1e-7;
    for (int block = 0; block < 4; ++block)
    {
        Eigen::Matrix<double, 8, 6> numerical;
        for (int dimension = 0; dimension < 6; ++dimension)
        {
            Eigen::Matrix<double, 6, 1> delta = Eigen::Matrix<double, 6, 1>::Zero();
            delta(dimension) = epsilon;
            double perturbed[7];
            plus(poses[block], delta, perturbed);
            const double *perturbed_parameters[4] = {poses[0], poses[1], poses[2], poses[3]};
            perturbed_parameters[block] = perturbed;
            double perturbed_residuals[8];
            ASSERT_TRUE(factor.Evaluate(perturbed_parameters, perturbed_residuals, nullptr));
            numerical.col(dimension) =
                (Eigen::Map<Eigen::Matrix<double, 8, 1>>(perturbed_residuals) -
                 Eigen::Map<Eigen::Matrix<double, 8, 1>>(residuals)) / epsilon;
        }
        const Eigen::Map<Eigen::Matrix<double, 8, 7, Eigen::RowMajor>> analytic(jacobian_storage[block]);
        EXPECT_LT((analytic.leftCols<6>() - numerical).cwiseAbs().maxCoeff(), 2e-4)
            << "parameter block " << block;
    }
}

TEST(TagPosePriorFactor, ZeroAtPrior)
{
    const Eigen::Vector3d p(1.0, -2.0, 0.3);
    const Eigen::Quaterniond q(Eigen::AngleAxisd(0.2, Eigen::Vector3d::UnitY()));
    TagPosePriorFactor factor(p, q, Eigen::Vector3d::Constant(0.1),
                              Eigen::Vector3d::Constant(0.2));
    double pose[7];
    setPose(pose, p, q);
    const double *parameters[] = {pose};
    double residuals[6];
    ASSERT_TRUE(factor.Evaluate(parameters, residuals, nullptr));
    EXPECT_LT((Eigen::Map<Eigen::Matrix<double, 6, 1>>(residuals).norm()), 1e-12);
}

TEST(TagCenterProjectionFactor, ZeroAtCenterAndIgnoresTagRotation)
{
    double poses[4][7];
    setPose(poses[0], {0.2, -0.1, 0.05},
            Eigen::Quaterniond(Eigen::AngleAxisd(0.08, Eigen::Vector3d::UnitX())));
    setPose(poses[1], {0.04, -0.01, 0.02},
            Eigen::Quaterniond(Eigen::AngleAxisd(-0.03, Eigen::Vector3d::UnitY())));
    setPose(poses[2], {1.0, 0.4, -0.2},
            Eigen::Quaterniond(Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitZ())));
    setPose(poses[3], {2.0, 0.3, 2.5},
            Eigen::Quaterniond(Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitX())));

    const Eigen::Vector3d p_vb(poses[0][0], poses[0][1], poses[0][2]);
    const Eigen::Quaterniond q_vb(poses[0][6], poses[0][3], poses[0][4], poses[0][5]);
    const Eigen::Vector3d p_bc(poses[1][0], poses[1][1], poses[1][2]);
    const Eigen::Quaterniond q_bc(poses[1][6], poses[1][3], poses[1][4], poses[1][5]);
    const Eigen::Vector3d p_mv(poses[2][0], poses[2][1], poses[2][2]);
    const Eigen::Quaterniond q_mv(poses[2][6], poses[2][3], poses[2][4], poses[2][5]);
    const Eigen::Vector3d p_mt(poses[3][0], poses[3][1], poses[3][2]);
    const Eigen::Vector3d p_v = q_mv.inverse() * (p_mt - p_mv);
    const Eigen::Vector3d p_b = q_vb.inverse() * (p_v - p_vb);
    const Eigen::Vector3d p_c = q_bc.inverse() * (p_b - p_bc);

    TagObservation observation;
    for (int i = 0; i < 4; ++i)
        observation.rays[i] = p_c.normalized();

    TagCenterProjectionFactor factor(observation, 2.0 * M_PI / 180.0);
    const double *parameters[4] = {poses[0], poses[1], poses[2], poses[3]};
    double residuals[2];
    ASSERT_TRUE(factor.Evaluate(parameters, residuals, nullptr));
    EXPECT_LT((Eigen::Map<Eigen::Vector2d>(residuals).norm()), 1e-12);

    setPose(poses[3], p_mt,
            Eigen::Quaterniond(Eigen::AngleAxisd(0.7, Eigen::Vector3d::UnitY())));
    ASSERT_TRUE(factor.Evaluate(parameters, residuals, nullptr));
    EXPECT_LT((Eigen::Map<Eigen::Vector2d>(residuals).norm()), 1e-12);
}

TEST(TagPosePriorFactor, AnalyticJacobianMatchesLocalFiniteDifferences)
{
    const Eigen::Vector3d prior_position(1.0, -2.0, 0.3);
    const Eigen::Quaterniond prior_orientation(
        Eigen::AngleAxisd(0.2, Eigen::Vector3d::UnitY()));
    TagPosePriorFactor factor(prior_position, prior_orientation,
                              Eigen::Vector3d(0.1, 0.2, 0.3),
                              Eigen::Vector3d(0.15, 0.2, 0.25));
    double pose[7];
    setPose(pose, prior_position + Eigen::Vector3d(0.02, -0.03, 0.04),
            prior_orientation * Eigen::Quaterniond(
                Eigen::AngleAxisd(0.12, Eigen::Vector3d(0.3, -0.5, 0.2).normalized())));
    const double *parameters[] = {pose};
    double residuals[6];
    double jacobian_storage[6 * 7];
    double *jacobians[] = {jacobian_storage};
    ASSERT_TRUE(factor.Evaluate(parameters, residuals, jacobians));

    constexpr double epsilon = 1e-7;
    Eigen::Matrix<double, 6, 6> numerical;
    for (int dimension = 0; dimension < 6; ++dimension)
    {
        Eigen::Matrix<double, 6, 1> delta = Eigen::Matrix<double, 6, 1>::Zero();
        delta(dimension) = epsilon;
        double perturbed[7];
        plus(pose, delta, perturbed);
        const double *perturbed_parameters[] = {perturbed};
        double perturbed_residuals[6];
        ASSERT_TRUE(factor.Evaluate(perturbed_parameters, perturbed_residuals, nullptr));
        numerical.col(dimension) =
            (Eigen::Map<Eigen::Matrix<double, 6, 1>>(perturbed_residuals) -
             Eigen::Map<Eigen::Matrix<double, 6, 1>>(residuals)) / epsilon;
    }
    const Eigen::Map<Eigen::Matrix<double, 6, 7, Eigen::RowMajor>> analytic(jacobian_storage);
    EXPECT_LT((analytic.leftCols<6>() - numerical).cwiseAbs().maxCoeff(), 2e-4);
}

TEST(TagBodyPosePriorFactor, ZeroAtComposedMapBodyPose)
{
    double body_pose[7];
    double map_to_vio[7];
    const Eigen::Vector3d p_vb(0.4, -0.2, 0.1);
    const Eigen::Quaterniond q_vb(
        Eigen::AngleAxisd(0.15, Eigen::Vector3d(0.3, 0.4, -0.2).normalized()));
    const Eigen::Vector3d p_mv(1.0, 0.5, -0.3);
    const Eigen::Quaterniond q_mv(Eigen::AngleAxisd(-0.2, Eigen::Vector3d::UnitZ()));
    setPose(body_pose, p_vb, q_vb);
    setPose(map_to_vio, p_mv, q_mv);

    const Eigen::Vector3d measured_position = p_mv + q_mv * p_vb;
    const Eigen::Quaterniond measured_orientation = (q_mv * q_vb).normalized();
    std::unique_ptr<ceres::CostFunction> factor(TagBodyPosePriorFactor::Create(
        measured_position, measured_orientation,
        Eigen::Vector3d::Constant(0.01),
        Eigen::Vector3d::Constant(2.0 * M_PI / 180.0)));

    const double *parameters[2] = {body_pose, map_to_vio};
    double residuals[6];
    ASSERT_TRUE(factor->Evaluate(parameters, residuals, nullptr));
    EXPECT_LT((Eigen::Map<Eigen::Matrix<double, 6, 1>>(residuals).norm()), 1e-9);
}

TEST(TagBodyPosePriorFactor, NonZeroForBodyPoseError)
{
    double body_pose[7];
    double map_to_vio[7];
    const Eigen::Vector3d p_vb(0.4, -0.2, 0.1);
    const Eigen::Quaterniond q_vb(Eigen::Quaterniond::Identity());
    const Eigen::Vector3d p_mv(1.0, 0.5, -0.3);
    const Eigen::Quaterniond q_mv(Eigen::Quaterniond::Identity());
    setPose(body_pose, p_vb + Eigen::Vector3d(0.02, 0.0, 0.0),
            q_vb * Eigen::Quaterniond(Eigen::AngleAxisd(0.05, Eigen::Vector3d::UnitY())));
    setPose(map_to_vio, p_mv, q_mv);

    std::unique_ptr<ceres::CostFunction> factor(TagBodyPosePriorFactor::Create(
        p_mv + p_vb, q_mv * q_vb,
        Eigen::Vector3d::Constant(0.01),
        Eigen::Vector3d::Constant(0.05)));

    const double *parameters[2] = {body_pose, map_to_vio};
    double residuals[6];
    ASSERT_TRUE(factor->Evaluate(parameters, residuals, nullptr));
    const Eigen::Map<Eigen::Matrix<double, 6, 1>> residual(residuals);
    EXPECT_GT(residual.head<3>().norm(), 1.0);
    EXPECT_GT(residual.tail<3>().norm(), 0.5);
}

int main(int argc, char **argv)
{
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}

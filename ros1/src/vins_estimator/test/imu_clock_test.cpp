// SPDX-License-Identifier: GPL-3.0-only
// Regression for the relative device clock emitted by the X5 input tools.
#include <memory>
#include <gtest/gtest.h>
#include <ros/time.h>
#include "../src/estimator/estimator.h"

namespace
{
std::unique_ptr<Estimator> initializedEstimator()
{
    ros::Time::init();
    IMU_FREQ = 500.0;
    WARN_IMU_DURATION = 0;
    auto estimator = std::unique_ptr<Estimator>(new Estimator());
    estimator->latest_time = 1.0;
    estimator->fast_prop_inited = true;
    estimator->latest_P.setZero();
    estimator->latest_V = Eigen::Vector3d(1.0, 0.0, 0.0);
    estimator->latest_Q.setIdentity();
    estimator->latest_Ba.setZero();
    estimator->latest_Bg.setZero();
    estimator->latest_acc_0 = Eigen::Vector3d(0.0, 0.0, 9.80665);
    estimator->latest_gyr_0.setZero();
    estimator->g = estimator->latest_acc_0;
    return estimator;
}
}

TEST(ImuClock, PropagatesBeforeTenSeconds)
{
    auto estimator = initializedEstimator();
    estimator->fastPredictIMU(1.002, estimator->latest_acc_0, Eigen::Vector3d::Zero());
    EXPECT_DOUBLE_EQ(estimator->latest_time, 1.002);
    EXPECT_NEAR(estimator->latest_P.x(), 0.002, 1e-12);
    EXPECT_NEAR(estimator->latest_P.y(), 0.0, 1e-12);
    EXPECT_NEAR(estimator->latest_P.z(), 0.0, 1e-12);
    EXPECT_NEAR(estimator->latest_V.x(), 1.0, 1e-12);
}

TEST(ImuClock, IgnoresDuplicateAndOlderSamples)
{
    auto estimator = initializedEstimator();
    estimator->fastPredictIMU(1.0, estimator->latest_acc_0, Eigen::Vector3d::Zero());
    estimator->fastPredictIMU(0.998, estimator->latest_acc_0, Eigen::Vector3d::Zero());
    EXPECT_DOUBLE_EQ(estimator->latest_time, 1.0);
    EXPECT_DOUBLE_EQ(estimator->latest_P.norm(), 0.0);
}

TEST(ImuClock, WaitsForStateInitialization)
{
    auto estimator = initializedEstimator();
    estimator->fast_prop_inited = false;
    estimator->fastPredictIMU(1.002, estimator->latest_acc_0, Eigen::Vector3d::Zero());
    EXPECT_DOUBLE_EQ(estimator->latest_time, 1.0);
    EXPECT_DOUBLE_EQ(estimator->latest_P.norm(), 0.0);
}

int main(int argc, char **argv)
{
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}

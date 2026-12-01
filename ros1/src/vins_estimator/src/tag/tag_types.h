#pragma once

#include <array>
#include <cmath>
#include <vector>
#include <Eigen/Dense>
#include <Eigen/StdVector>

struct TagObservation
{
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    int id = -1;
    int camera_index = 0;
    double timestamp = 0.0;
    int hamming = 0;
    double decision_margin = 0.0;
    bool valid = true;

    std::array<Eigen::Vector2d, 4> pixels;
    std::array<Eigen::Vector3d, 4> rays;
    std::array<Eigen::Matrix<double, 2, 3>, 4> tangent_bases;
    std::array<Eigen::Matrix2d, 4> sqrt_information;
};

struct RawTagDetection
{
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    int id = -1;
    int camera_index = 0;
    int hamming = 0;
    double decision_margin = 0.0;
    std::array<Eigen::Vector2d, 4> corners;
    std::array<double, 4> corner_sigma_px;
};

struct RawTagDetectionFrame
{
    double timestamp = 0.0;
    double arrival_time = 0.0;
    std::vector<RawTagDetection, Eigen::aligned_allocator<RawTagDetection>> detections;
};

struct TagPosePriorMeasurement
{
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    double timestamp = 0.0;
    double arrival_time = 0.0;
    Eigen::Vector3d position = Eigen::Vector3d::Zero();
    Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity();
    Eigen::Vector3d position_sigma = Eigen::Vector3d::Constant(0.01);
    Eigen::Vector3d rotation_sigma = Eigen::Vector3d::Constant(3.0 * M_PI / 180.0);
    bool valid = true;
};

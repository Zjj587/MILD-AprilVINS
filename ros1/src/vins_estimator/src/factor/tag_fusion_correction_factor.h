#pragma once

#include <ceres/ceres.h>
#include <eigen3/Eigen/Dense>

class TagFusionPositionFactor : public ceres::SizedCostFunction<3, 7, 3>
{
  public:
    TagFusionPositionFactor(const Eigen::Vector3d &target_position,
                            const Eigen::Vector3d &position_sigma);

    bool Evaluate(double const *const *parameters, double *residuals,
                  double **jacobians) const override;

  private:
    Eigen::Vector3d target_position_;
    Eigen::Vector3d inverse_position_sigma_;
};

class TagCorrectionPriorFactor : public ceres::SizedCostFunction<3, 3>
{
  public:
    explicit TagCorrectionPriorFactor(const Eigen::Vector3d &position_sigma);

    bool Evaluate(double const *const *parameters, double *residuals,
                  double **jacobians) const override;

  private:
    Eigen::Vector3d inverse_position_sigma_;
};

class TagCorrectionSmoothFactor : public ceres::SizedCostFunction<3, 3, 3>
{
  public:
    explicit TagCorrectionSmoothFactor(const Eigen::Vector3d &position_sigma);

    bool Evaluate(double const *const *parameters, double *residuals,
                  double **jacobians) const override;

  private:
    Eigen::Vector3d inverse_position_sigma_;
};

class TagCorrectionMotionFactor
    : public ceres::SizedCostFunction<6, 3, 3, 3, 3>
{
  public:
    TagCorrectionMotionFactor(double dt,
                              const Eigen::Vector3d &position_sigma,
                              const Eigen::Vector3d &velocity_sigma);

    bool Evaluate(double const *const *parameters, double *residuals,
                  double **jacobians) const override;

  private:
    double dt_;
    Eigen::Vector3d inverse_position_sigma_;
    Eigen::Vector3d inverse_velocity_sigma_;
};

class TagFusionMapPositionFactor : public ceres::SizedCostFunction<3, 3>
{
  public:
    TagFusionMapPositionFactor(const Eigen::Vector3d &target_position,
                               const Eigen::Vector3d &position_sigma);

    bool Evaluate(double const *const *parameters, double *residuals,
                  double **jacobians) const override;

  private:
    Eigen::Vector3d target_position_;
    Eigen::Vector3d inverse_position_sigma_;
};

class TagFusionMapRelativePositionFactor
    : public ceres::SizedCostFunction<3, 3, 3>
{
  public:
    TagFusionMapRelativePositionFactor(const Eigen::Vector3d &relative_position,
                                       const Eigen::Vector3d &position_sigma);

    bool Evaluate(double const *const *parameters, double *residuals,
                  double **jacobians) const override;

  private:
    Eigen::Vector3d relative_position_;
    Eigen::Vector3d inverse_position_sigma_;
};

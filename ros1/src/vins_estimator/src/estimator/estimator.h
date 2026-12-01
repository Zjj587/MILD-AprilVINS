/*******************************************************
 * Copyright (C) 2019, Aerial Robotics Group, Hong Kong University of Science and Technology
 * 
 * This file is part of VINS.
 * 
 * Licensed under the GNU General Public License v3.0;
 * you may not use this file except in compliance with the License.
 *******************************************************/

#pragma once
 
#include <thread>
#include <mutex>
#include <std_msgs/Header.h>
#include <std_msgs/Float32.h>
#include <ceres/ceres.h>
#include <unordered_map>
#include <queue>
#include <deque>
#include <array>
#include <cmath>
#include <limits>
#include <string>
#include <opencv2/core/eigen.hpp>
#include <eigen3/Eigen/Dense>
#include <eigen3/Eigen/Geometry>

#include "parameters.h"
#include "feature_manager.h"
#include "../utility/utility.h"
#include "../utility/tic_toc.h"
#include "../initial/solve_5pts.h"
#include "../initial/initial_sfm.h"
#include "../initial/initial_alignment.h"
#include "../initial/initial_ex_rotation.h"
#include "../factor/imu_factor.h"
#include "../factor/pose_local_parameterization.h"
#include "../factor/marginalization_factor.h"
#include "../factor/projectionTwoFrameOneCamFactor.h"
#include "../factor/projectionTwoFrameTwoCamFactor.h"
#include "../factor/projectionOneFrameTwoCamFactor.h"
#include "../factor/notag_planar_motion_factor.h"
#include "../factor/tag_center_projection_factor.h"
#include "../factor/tag_projection_factor.h"
#include "../factor/tag_pose_prior_factor.h"
#include "../factor/tag_body_pose_prior_factor.h"
#include "../factor/tag_fusion_correction_factor.h"
#include "../factor/tag_relative_position_factor.h"
#include "../factor/tag_motion_prior_factor.h"
#include "../factor/tag_velocity_prior_factor.h"
#include "../factor/tag_pose_bridge_factor.h"
#include "../featureTracker/feature_tracker.h"
#include "../tag/tag_map.h"
#include "../tag/tag_types.h"
#include "../utility/opencv_cuda.h"


class DepthCamManager;

#include <atomic>


class Estimator
{
  public:
    Estimator();
    // MILD, 2026-12-01: stop worker threads before destroying the estimator.
    ~Estimator();
    std::atomic<bool> stop_requested{false};

    void setParameter();

    // interface
    void initFirstPose(Eigen::Vector3d p, Eigen::Matrix3d r);
    void inputIMU(double t, const Vector3d &linearAcceleration, const Vector3d &angularVelocity);
    void inputFeature(double t, const FeatureFrame &featureFrame);
    void inputTagDetections(const RawTagDetectionFrame &detections);
    void inputTagPosePrior(const TagPosePriorMeasurement &measurement);
    void inputImage(double t, const cv::Mat &_img, const cv::Mat &_img1 = cv::Mat());

    bool is_next_odometry_frame();
    void inputFisheyeImage(double t, const CvCudaImages & up_imgs, const CvCudaImages & down_imgs, bool is_blank_init = false);
    void inputFisheyeImage(double t, const CvImages & fisheye_imgs_up, const CvImages & fisheye_imgs_down);
    void processIMU(double t, double dt, const Vector3d &linear_acceleration, const Vector3d &angular_velocity);
    void processImage(const FeatureFrame &image, const double header);
    void processMeasurements();

    void processDepthGeneration();

    // internal
    void clearState();
    bool initialStructure();
    bool visualInitialAlign();
    bool relativePose(Matrix3d &relative_R, Vector3d &relative_T, int &l);
    void slideWindow();
    void slideWindowNew();
    void slideWindowOld();
    void optimization();
    void optimizationVinsOnly();
    void vector2doubleVinsOnly();
    void double2vectorVinsOnly();
    void vector2double();
    void double2vector();
    bool failureDetection();
    bool getIMUInterval(double t0, double t1, vector<pair<double, Eigen::Vector3d>> &accVector, 
                                              vector<pair<double, Eigen::Vector3d>> &gyrVector);
    void getPoseInWorldFrame(Eigen::Matrix4d &T);
    void getPoseInWorldFrame(int index, Eigen::Matrix4d &T);
    void predictPtsInNextFrame();
    void outliersRejection(set<int> &removeIndex);
    double reprojectionError(Matrix3d &Ri, Vector3d &Pi, Matrix3d &rici, Vector3d &tici,
                                     Matrix3d &Rj, Vector3d &Pj, Matrix3d &ricj, Vector3d &ticj, 
                                     double depth, Vector3d &uvi, Vector3d &uvj);
    void updateLatestStates();
    bool saveTagMap();
    bool getMapToVio(Eigen::Vector3d &translation, Eigen::Matrix3d &rotation) const
    {
        std::lock_guard<std::mutex> lock(map_transform_mutex);
        if (!ENABLE_TAGS || !published_map_alignment_ready)
            return false;
        translation = published_map_t_vio;
        rotation = published_map_R_vio;
        return true;
    }
    bool getTagPosePriorForFrame(int index, TagPosePriorMeasurement &measurement) const
    {
        if (!ENABLE_TAGS || !TAG_POSE_PRIOR_ENABLE || index < 0 || index > WINDOW_SIZE)
            return false;
        const auto &priors = tag_pose_priors[index];
        for (auto it = priors.rbegin(); it != priors.rend(); ++it)
        {
            if (it->valid)
            {
                measurement = *it;
                return true;
            }
        }
        return false;
    }
    bool getTagPosePriorForOutput(double frame_timestamp, TagPosePriorMeasurement &measurement) const
    {
        if (!ENABLE_TAGS || !TAG_POSE_PRIOR_ENABLE || !latest_tag_pose_prior_output_valid)
            return false;
        if (std::abs(latest_tag_pose_prior_output_frame_timestamp - frame_timestamp) > 1e-9)
            return false;
        measurement = latest_tag_pose_prior_output;
        return true;
    }
    Eigen::Vector3d getTagPosePriorFusionCorrectionForFrame(int index) const
    {
        if (!ENABLE_TAGS || !TAG_POSE_PRIOR_ENABLE ||
            !TAG_POSE_PRIOR_FUSION_CORRECTION_ENABLE ||
            !TAG_POSE_PRIOR_FUSION_CORRECTION_OUTPUT_ENABLE ||
            index < 0 || index > WINDOW_SIZE)
            return Eigen::Vector3d::Zero();
        return tag_position_corrections[index];
    }
    bool getTagPosePriorFusionPositionForFrame(int index,
                                               Eigen::Vector3d &position) const
    {
        if (!ENABLE_TAGS || !TAG_POSE_PRIOR_ENABLE ||
            !TAG_POSE_PRIOR_FUSION_POSITION_ENABLE ||
            !TAG_POSE_PRIOR_FUSION_POSITION_OUTPUT_ENABLE ||
            index < 0 || index > WINDOW_SIZE)
            return false;
        position = tag_fusion_positions[index];
        return position.allFinite() && position.squaredNorm() > 1e-18;
    }
    std::vector<TagState, Eigen::aligned_allocator<TagState>> getTagMapSnapshot() const
    {
        std::lock_guard<std::mutex> lock(tag_map_mutex);
        std::vector<TagState, Eigen::aligned_allocator<TagState>> snapshot;
        snapshot.reserve(tag_map.tags().size());
        for (const auto &entry : tag_map.tags())
            snapshot.push_back(entry.second);
        return snapshot;
    }
    void fastPredictIMU(double t, Eigen::Vector3d linear_acceleration, Eigen::Vector3d angular_velocity);
    bool IMUAvailable(double t);
    void initFirstIMUPose(vector<pair<double, Eigen::Vector3d>> &accVector);

    enum SolverFlag
    {
        INITIAL,
        NON_LINEAR
    };

    enum MarginalizationFlag
    {
        MARGIN_OLD = 0,
        MARGIN_SECOND_NEW = 1
    };

    std::mutex mBuf;
    std::mutex odomBuf;
    queue<pair<double, Eigen::Vector3d>> accBuf;
    queue<pair<double, Eigen::Vector3d>> gyrBuf;
    queue<pair<double,FeatureFrame >> featureBuf;
    double prevTime, curTime;
    bool openExEstimation;

    std::thread trackThread;
    std::thread processThread;
    std::thread depthThread;

    FeatureTracker::BaseFeatureTracker * featureTracker = nullptr;

    SolverFlag solver_flag;
    MarginalizationFlag  marginalization_flag;
    Vector3d g;

    Matrix3d ric[2];
    Vector3d tic[2];

    Vector3d        Ps[(WINDOW_SIZE + 1)];
    Vector3d        Vs[(WINDOW_SIZE + 1)];
    Matrix3d        Rs[(WINDOW_SIZE + 1)];
    Vector3d        Bas[(WINDOW_SIZE + 1)];
    Vector3d        Bgs[(WINDOW_SIZE + 1)];
    double td;

    Matrix3d back_R0, last_R, last_R0;
    Vector3d back_P0, last_P, last_P0;
    double Headers[(WINDOW_SIZE + 1)];

    IntegrationBase *pre_integrations[(WINDOW_SIZE + 1)] = {0};
    Vector3d acc_0, gyr_0;

    vector<double> dt_buf[(WINDOW_SIZE + 1)];
    vector<Vector3d> linear_acceleration_buf[(WINDOW_SIZE + 1)];
    vector<Vector3d> angular_velocity_buf[(WINDOW_SIZE + 1)];

    int frame_count;
    int sum_of_outlier, sum_of_back, sum_of_front, sum_of_invalid;
    int inputImageCnt;
    float sum_t_feature;
    int begin_time_count;

    FeatureManager f_manager;
    MotionEstimator m_estimator;
    InitialEXRotation initial_ex_rotation;

    bool first_imu;
    bool is_valid, is_key;
    bool failure_occur;

    vector<Vector3d> point_cloud;
    vector<Vector3d> margin_cloud;
    vector<Vector3d> key_poses;
    double initial_timestamp;


    double para_Pose[WINDOW_SIZE + 1][SIZE_POSE];
    double para_SpeedBias[WINDOW_SIZE + 1][SIZE_SPEEDBIAS];
    double para_Feature[NUM_OF_F][SIZE_FEATURE];
    std::vector<int> param_feature_id;
    std::map<int, int> param_feature_id_to_index;
    double para_Ex_Pose[2][SIZE_POSE];
    double para_Retrive_Pose[SIZE_POSE];
    double para_Td[1][1];
    double para_Tr[1][1];

    int loop_window_index;

    MarginalizationInfo *last_marginalization_info = nullptr;
    vector<double *> last_marginalization_parameter_blocks;

    map<double, ImageFrame> all_image_frame;
    IntegrationBase *tmp_pre_integration = nullptr;

    Eigen::Vector3d initP;
    Eigen::Matrix3d initR;

    double latest_time;
    Eigen::Vector3d latest_P, latest_V, latest_Ba, latest_Bg, latest_acc_0, latest_gyr_0;
    Eigen::Quaterniond latest_Q;
    bool fast_prop_inited;

    bool initFirstPoseFlag;

    DepthCamManager * depth_cam_manager = nullptr;

    queue<double> fisheye_imgs_stampBuf;

    queue<std::vector<cv::cuda::GpuMat>> fisheye_imgs_upBuf_cuda;
    queue<std::vector<cv::cuda::GpuMat>> fisheye_imgs_downBuf_cuda;

    queue<std::vector<cv::Mat>> fisheye_imgs_upBuf;
    queue<std::vector<cv::Mat>> fisheye_imgs_downBuf;
    queue<std::pair<double, EigenPose>> odometry_buf;

    std::deque<RawTagDetectionFrame> tagDetectionBuf;
    std::deque<TagPosePriorMeasurement> tagPosePriorBuf;
    std::deque<TagPosePriorMeasurement, Eigen::aligned_allocator<TagPosePriorMeasurement>>
        tagPosePriorHistory;
    double para_TagCorrection[WINDOW_SIZE + 1][3];
    double para_TagCorrectionVelocity[WINDOW_SIZE + 1][3];
    double para_TagFusionPosition[WINDOW_SIZE + 1][3];
    TagMap tag_map;
    std::array<std::vector<TagObservation, Eigen::aligned_allocator<TagObservation>>, WINDOW_SIZE + 1> tag_observations;
    std::array<std::vector<TagPosePriorMeasurement, Eigen::aligned_allocator<TagPosePriorMeasurement>>, WINDOW_SIZE + 1> tag_pose_priors;
    Vector3d tag_position_corrections[(WINDOW_SIZE + 1)];
    Vector3d tag_position_correction_velocities[(WINDOW_SIZE + 1)];
    Vector3d tag_fusion_positions[(WINDOW_SIZE + 1)];
    Eigen::Matrix3d map_R_vio = Eigen::Matrix3d::Identity();
    Eigen::Vector3d map_t_vio = Eigen::Vector3d::Zero();
    double para_MapToVio[SIZE_POSE];
    bool map_alignment_initialized = false;
    size_t tag_solve_count = 0;
    mutable std::mutex tag_map_mutex;
    Eigen::Matrix3d published_map_R_vio = Eigen::Matrix3d::Identity();
    Eigen::Vector3d published_map_t_vio = Eigen::Vector3d::Zero();
    bool published_map_alignment_ready = false;
    mutable std::mutex map_transform_mutex;
    Eigen::Matrix3d tag_output_correction_reference_R_vio = Eigen::Matrix3d::Identity();
    Eigen::Vector3d tag_output_correction_reference_t_vio = Eigen::Vector3d::Zero();
    bool tag_output_correction_reference_initialized = false;
    TagPosePriorMeasurement latest_tag_pose_prior_output;
    double latest_tag_pose_prior_output_frame_timestamp = 0.0;
    bool latest_tag_pose_prior_output_valid = false;
    std::array<double, WINDOW_SIZE + 1> tag_pose_prior_normalized_tag_weight;
    std::array<double, WINDOW_SIZE + 1> tag_pose_prior_normalized_vio_weight;

  private:
    struct TagPosePriorConfidenceStats
    {
        double translation_error = std::numeric_limits<double>::quiet_NaN();
        double rotation_error = std::numeric_limits<double>::quiet_NaN();
        double temporal_error = std::numeric_limits<double>::quiet_NaN();
        double covariance_scale = 1.0;
        double tag_self_scale = 1.0;
        double vio_consistency_scale = 1.0;
        double sigma_scale = 1.0;
        double tag_self_confidence = 1.0;
        double vio_consistency_confidence = std::numeric_limits<double>::quiet_NaN();
        bool covariance_used = false;
        bool temporal_used = false;
        bool vio_consistency_used = false;
        bool vins_healthy = false;
        std::string status = "unknown";
    };

    std::vector<TagObservation, Eigen::aligned_allocator<TagObservation>> takeTagObservations(double timestamp);
    std::vector<TagPosePriorMeasurement, Eigen::aligned_allocator<TagPosePriorMeasurement>> takeTagPosePriors(double timestamp);
    bool convertTagDetection(const RawTagDetection &raw, double timestamp, TagObservation &observation) const;
    bool tagFrameReady(double timestamp);
    bool tagPosePriorFrameReady(double timestamp);
    bool tryInitializeMapAlignment();
    bool tryInitializeMapAlignmentFromPosePriors();
    bool initializeTagFromObservation(TagState &tag, const TagObservation &observation, int frame);
    void initializeUnseenTagStates();
    void addTagFactors(ceres::Problem &problem, ceres::LossFunction *loss_function, int max_frame);
    void addTagPosePriorFactors(ceres::Problem &problem, ceres::LossFunction *loss_function, int max_frame);
    void addTagPosePriorFusionPositionFactors(
        ceres::Problem &problem,
        ceres::LossFunction *loss_function,
        int max_frame);
    void addTagPosePriorFusionCorrectionFactors(
        ceres::Problem &problem,
        ceres::LossFunction *loss_function,
        int max_frame);
    void addTagPosePriorRelativeFactors(ceres::Problem &problem,
                                        ceres::LossFunction *loss_function,
                                        int max_frame);
    void addTagPosePriorMotionFactors(ceres::Problem &problem,
                                      ceres::LossFunction *loss_function,
                                      int max_frame);
    void addTagPosePriorVelocityFactors(ceres::Problem &problem,
                                        ceres::LossFunction *loss_function,
                                        int max_frame);
    void addTagPosePriorBridgeFactors(ceres::Problem &problem,
                                      ceres::LossFunction *loss_function,
                                      int max_frame);
    void addTagPosePriorCarryFactors(ceres::Problem &problem,
                                     ceres::LossFunction *loss_function,
                                     int max_frame);
    void updateTagPosePriorNormalizedWeights(int max_frame);
    double tagPosePriorNormalizedTagSigmaScale(int frame) const;
    double tagPosePriorNormalizedVioResidualScale(int frame_i,
                                                  int frame_j) const;
    bool representativeTagPosePriorPosition(int frame, Eigen::Vector3d &position,
                                            double &timestamp) const;
    bool representativePreparedTagPosePriorPosition(int frame,
                                                   Eigen::Vector3d &position,
                                                   double &timestamp,
                                                   double &sigma_scale) const;
    bool nearestTagPosePriorHistoryPosition(int frame, double target_timestamp,
                                            double max_dt,
                                            Eigen::Vector3d &position,
                                            double &timestamp,
                                            double &sigma_scale);
    bool fusionCorrectionPriorPosition(int frame, Eigen::Vector3d &position,
                                       double &timestamp,
                                       double &sigma_scale);
    bool fusionPositionPriorPosition(int frame, Eigen::Vector3d &position,
                                     double &timestamp,
                                     double &sigma_scale);
    Eigen::Vector3d tagPosePriorBodyPosition(
        const TagPosePriorMeasurement &measurement) const;
    void seedTagPosePriorInitialGuess(int max_frame);
    void seedTagPosePriorFusionPositions(int max_frame);
    void seedTagPosePriorFusionCorrections(int max_frame);
    void seedTagPosePriorFusionCorrectionVelocities(int max_frame);
    void applyTagPosePriorStateCorrection(int max_frame);
    void refineMapAlignmentFromTagPosePriors(int max_frame);
    void applyTagPosePriorOutputCorrection(int frame);
    void rejectTagOutliers();
    ceres::CostFunction *createTagProjectionCost(const TagObservation &observation,
                                                 const TagState &tag) const;
    double tagObservationResidualRms(const TagObservation &observation,
                                     const TagState &tag,
                                     const double *const *parameters) const;
    bool tagPosePriorPassesGate(int frame, const TagPosePriorMeasurement &measurement,
                                double &translation_error, double &rotation_error) const;
    bool computeTagPosePriorResiduals(int frame, const TagPosePriorMeasurement &measurement,
                                      double &translation_error,
                                      double &rotation_error) const;
    double tagPosePriorTemporalResidual(int frame,
                                        const TagPosePriorMeasurement &measurement) const;
    double tagPosePriorBufferTemporalResidual(
        std::deque<TagPosePriorMeasurement>::const_iterator measurement,
        const std::deque<TagPosePriorMeasurement> &buffer) const;
    bool prepareTagPosePriorForFactor(int frame, const TagPosePriorMeasurement &measurement,
                                      TagPosePriorMeasurement &adjusted_measurement,
                                      TagPosePriorConfidenceStats &stats) const;
    struct TagPosePriorFuserSample
    {
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW
        double timestamp = 0.0;
        Eigen::Vector3d position = Eigen::Vector3d::Zero();
        Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity();
        bool temporal_keep = true;
        bool vins_keep = false;
        double residual = std::numeric_limits<double>::quiet_NaN();
    };
    bool updateVinsInformedTagPosePriorOutput(int frame, double frame_timestamp);
    void trimTagPosePriorFuserHistory(double horizon);
    bool tagPosePriorFuserTemporalKeep(const TagPosePriorFuserSample &sample) const;
    bool interpolateVinsFuserPosition(double timestamp, Eigen::Vector3d &position) const;
    bool fitTagPosePriorFuserTransform(Eigen::Matrix3d &rotation,
                                       Eigen::Vector3d &translation,
                                       double &rmse);
    std::deque<TagPosePriorFuserSample, Eigen::aligned_allocator<TagPosePriorFuserSample>>
        tag_pose_prior_fuser_tags;
    std::deque<TagPosePriorFuserSample, Eigen::aligned_allocator<TagPosePriorFuserSample>>
        tag_pose_prior_fuser_vins;
    Eigen::Matrix3d tag_pose_prior_fuser_R_vio = Eigen::Matrix3d::Identity();
    Eigen::Vector3d tag_pose_prior_fuser_t_vio = Eigen::Vector3d::Zero();
    bool tag_pose_prior_fuser_fit_ready = false;
    bool tag_pose_prior_fuser_gate_bypassed = false;
    int tag_pose_prior_fuser_fit_pairs = 0;
    int tag_pose_prior_fuser_fit_inliers = 0;
    double tag_pose_prior_fuser_fit_rmse = std::numeric_limits<double>::quiet_NaN();
    double tag_pose_prior_fuser_effective_threshold =
        std::numeric_limits<double>::quiet_NaN();
    static Eigen::Matrix<double, 2, 3> tangentBasis(const Eigen::Vector3d &ray);

};

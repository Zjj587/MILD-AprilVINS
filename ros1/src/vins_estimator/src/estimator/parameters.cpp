/*******************************************************
 * Copyright (C) 2019, Aerial Robotics Group, Hong Kong University of Science and Technology
 * 
 * This file is part of VINS.
 * 
 * Licensed under the GNU General Public License v3.0;
 * you may not use this file except in compliance with the License.
 *******************************************************/

#include "parameters.h"

#include <algorithm>

double INIT_DEPTH;
double MIN_PARALLAX;
double ACC_N, ACC_W;
double GYR_N, GYR_W;
double THRES_OUTLIER;
double triangulate_max_err = 0.5;

double IMU_FREQ;
double IMAGE_FREQ;

std::vector<Eigen::Matrix3d> RIC;
std::vector<Eigen::Vector3d> TIC;

Eigen::Vector3d G{0.0, 0.0, 9.8};

double BIAS_ACC_THRESHOLD;
double BIAS_GYR_THRESHOLD;
double SOLVER_TIME;
int NUM_ITERATIONS;
int ESTIMATE_EXTRINSIC;
int ESTIMATE_TD;
int ROLLING_SHUTTER;
std::string EX_CALIB_RESULT_PATH;
std::string VINS_RESULT_PATH;
std::string OUTPUT_FOLDER;
std::string IMU_TOPIC;
int ROW, WIDTH;
int SHOW_WIDTH;
double TD;
int NUM_OF_CAM;
int STEREO;
int FISHEYE;
double FISHEYE_FOV;
int enable_up_top;
int enable_down_top;
int enable_up_side;
int enable_down_side;
int enable_rear_side;

int USE_VXWORKS;
double depth_estimate_baseline;

int USE_IMU;
int USE_GPU;
int ENABLE_DOWNSAMPLE;
int PUB_RECTIFY;
int USE_ORB;
Eigen::Matrix3d rectify_R_left;
Eigen::Matrix3d rectify_R_right;
map<int, Eigen::Vector3d> pts_gt;
std::string IMAGE0_TOPIC, IMAGE1_TOPIC;
std::string COMP_IMAGE0_TOPIC, COMP_IMAGE1_TOPIC;
int IS_COMP_IMAGES;
std::string FISHEYE_MASK;
std::vector<std::string> CAM_NAMES;
std::string depth_config;
int MAX_CNT;
int TOP_PTS_CNT;
int SIDE_PTS_CNT;
int MAX_SOLVE_CNT;
int RGB_DEPTH_CLOUD;
int ENABLE_DEPTH;
int ENABLE_PERF_OUTPUT;
int MIN_DIST;
double F_THRESHOLD;
int SHOW_TRACK;
int FLOW_BACK;
int LINE_PLANE_FEATURE_ENABLE = 0;
int LINE_PLANE_BALANCE_ENABLE = 0;
int LINE_PLANE_AFTER_INIT_ONLY = 1;
int LINE_PLANE_TOP_EXTRA_CNT = 0;
int LINE_PLANE_SIDE_EXTRA_CNT = 0;
double LINE_PLANE_MIN_LENGTH_PX = 35.0;
double LINE_PLANE_SAMPLE_STEP_PX = 18.0;
int LINE_PLANE_MIN_DIST = 12;
int LINE_PLANE_TOP_GRID_ROWS = 2;
int LINE_PLANE_SIDE_GRID_ROWS = 2;
double LINE_PLANE_MIN_LACK_RATIO = 0.25;
int LINE_PLANE_ENDPOINT_RADIUS_PX = 8;
int LINE_PLANE_INTERSECTION_ENABLE = 1;
double LINE_PLANE_MIN_INTERSECTION_ANGLE_DEG = 20.0;

int NOTAG_PLANAR_PRIOR_ENABLE = 0;
double NOTAG_PLANAR_Z_SIGMA = 0.05;
double NOTAG_PLANAR_UP_SIGMA = 0.08;

int WARN_IMU_DURATION;
int PUB_FLATTEN;
int FLATTEN_COLOR;
int PUB_FLATTEN_FREQ;
int VIO_INPUT_FRAME_STRIDE = 2;
int VIO_INPUT_FRAME_PHASE = 0;
int TAG_DISABLED_VINS_ONLY_BACKEND = 0;

int ENABLE_TAGS = 0;
std::string TAG_MAP_FILE;
std::string TAG_MAP_OUTPUT;
std::string TAG_DETECTION_TOPIC = "/tag_detections";
std::string TAG_MAP_FRAME = "map";
std::string TAG_VIO_FRAME = "world";
int TAG_REFINE_MAP = 1;
int TAG_FIX_MAP_ALIGNMENT_AFTER_INIT = 0;
double TAG_SYNC_TOLERANCE = 0.005;
double TAG_WAIT_TIMEOUT = 0.030;
double TAG_DEFAULT_CORNER_SIGMA_PX = 0.5;
std::string TAG_FACTOR_MODE = "corners";
double TAG_CENTER_SIGMA = 2.0 * M_PI / 180.0;
double TAG_HUBER_DELTA = 3.0;
double TAG_OUTLIER_ANGLE = 3.0 * M_PI / 180.0;
double TAG_MIN_DECISION_MARGIN = 20.0;
int TAG_MAX_HAMMING = 0;
double TAG_MIN_EDGE_PX = 12.0;
double TAG_MIN_RAY_Z = 0.0;
int TAG_AUTOSAVE_EVERY_N_SOLVES = 100;
int TAG_ALIGNMENT_ROBUST_INIT = 1;
int TAG_ALIGNMENT_MIN_RESIDUALS = 12;
int TAG_ALIGNMENT_MIN_TAGS = 3;
double TAG_ALIGNMENT_INIT_GATE = 0.0;
double TAG_ALIGNMENT_MEDIAN_GATE = 10.0 * M_PI / 180.0;
double TAG_ALIGNMENT_P90_GATE = 12.0 * M_PI / 180.0;
int TAG_POSE_PRIOR_ENABLE = 0;
std::string TAG_POSE_PRIOR_TOPIC = "/tag_pose_prior";
std::string TAG_POSE_PRIOR_FACTOR_MODE = "map_body";
double TAG_POSE_PRIOR_SYNC_TOLERANCE = 0.020;
double TAG_POSE_PRIOR_INPUT_TIME_OFFSET = 0.0;
int TAG_POSE_PRIOR_INTERPOLATE_ENABLE = 0;
double TAG_POSE_PRIOR_INTERPOLATION_MAX_SUPPORT = 0.020;
double TAG_POSE_PRIOR_POSITION_SIGMA = 0.010;
double TAG_POSE_PRIOR_ROTATION_SIGMA = 3.0 * M_PI / 180.0;
Eigen::Vector3d TAG_POSE_PRIOR_BODY_TRANSLATION = Eigen::Vector3d::Zero();
int TAG_POSE_PRIOR_USE_MESSAGE_COVARIANCE = 1;
double TAG_POSE_PRIOR_HUBER_DELTA = 3.0;
double TAG_POSE_PRIOR_MAX_TRANSLATION_ERROR = 0.20;
double TAG_POSE_PRIOR_MAX_ROTATION_ERROR = 30.0 * M_PI / 180.0;
int TAG_POSE_PRIOR_ALIGNMENT_POSITION_ONLY_ENABLE = 0;
int TAG_POSE_PRIOR_ALIGNMENT_POSITION_ONLY_MIN_PAIRS = 8;
double TAG_POSE_PRIOR_ALIGNMENT_POSITION_ONLY_MAX_PAIR_ERROR = 0.20;
int TAG_POSE_PRIOR_CONFIDENCE_ENABLE = 0;
int TAG_POSE_PRIOR_SELF_CONFIDENCE_ENABLE = 1;
int TAG_POSE_PRIOR_COVARIANCE_CONFIDENCE_ENABLE = 0;
int TAG_POSE_PRIOR_TEMPORAL_CONFIDENCE_ENABLE = 1;
std::string TAG_POSE_PRIOR_TEMPORAL_MODEL = "median";
double TAG_POSE_PRIOR_TEMPORAL_WINDOW = 0.50;
double TAG_POSE_PRIOR_TEMPORAL_THRESHOLD = 0.10;
int TAG_POSE_PRIOR_TEMPORAL_MIN_SAMPLES = 5;
int TAG_POSE_PRIOR_TEMPORAL_HARD_REJECT_ENABLE = 0;
double TAG_POSE_PRIOR_TEMPORAL_HARD_REJECT_THRESHOLD = 0.005;
int TAG_POSE_PRIOR_VIO_CONSISTENCY_ENABLE = 1;
int TAG_POSE_PRIOR_VIO_CONSISTENCY_MIN_WINDOW_FRAMES = WINDOW_SIZE;
int TAG_POSE_PRIOR_SOFT_GATE_ENABLE = 1;
double TAG_POSE_PRIOR_SOFT_TRANSLATION_THRESHOLD = 0.080;
double TAG_POSE_PRIOR_SOFT_ROTATION_THRESHOLD = 10.0 * M_PI / 180.0;
double TAG_POSE_PRIOR_MAX_SIGMA_SCALE = 30.0;
double TAG_POSE_PRIOR_CONFIDENCE_HARD_REJECT_TRANSLATION = 0.0;
double TAG_POSE_PRIOR_CONFIDENCE_HARD_REJECT_ROTATION = 0.0;
int TAG_POSE_PRIOR_HEALTH_LOG_ENABLE = 0;
std::string TAG_POSE_PRIOR_HEALTH_LOG_PATH;
int TAG_POSE_PRIOR_SEED_ENABLE = 0;
double TAG_POSE_PRIOR_SEED_ALPHA = 1.0;
double TAG_POSE_PRIOR_SEED_ROTATION_ALPHA = 0.0;
int TAG_POSE_PRIOR_MAP_ALIGNMENT_REFINE_ENABLE = 0;
int TAG_POSE_PRIOR_MAP_ALIGNMENT_REFINE_MIN_PAIRS = 5;
double TAG_POSE_PRIOR_MAP_ALIGNMENT_REFINE_MAX_PAIR_ERROR = 0.050;
double TAG_POSE_PRIOR_MAP_ALIGNMENT_REFINE_ALPHA = 0.25;
double TAG_POSE_PRIOR_MAP_ALIGNMENT_REFINE_MAX_TRANSLATION_STEP = 0.030;
double TAG_POSE_PRIOR_MAP_ALIGNMENT_REFINE_MAX_ROTATION_STEP = 3.0 * M_PI / 180.0;
int TAG_POSE_PRIOR_STATE_CORRECTION_ENABLE = 0;
std::string TAG_POSE_PRIOR_STATE_CORRECTION_SCOPE = "latest";
double TAG_POSE_PRIOR_STATE_CORRECTION_ALPHA = 0.50;
double TAG_POSE_PRIOR_STATE_CORRECTION_ROTATION_ALPHA = 0.0;
double TAG_POSE_PRIOR_STATE_CORRECTION_MAX_TRANSLATION_STEP = 0.050;
double TAG_POSE_PRIOR_STATE_CORRECTION_MAX_ROTATION_STEP = 30.0 * M_PI / 180.0;
int TAG_POSE_PRIOR_RELATIVE_ENABLE = 0;
double TAG_POSE_PRIOR_RELATIVE_MAX_DT = 0.12;
double TAG_POSE_PRIOR_RELATIVE_POSITION_SIGMA = 0.001;
int TAG_POSE_PRIOR_FUSION_CORRECTION_ENABLE = 0;
int TAG_POSE_PRIOR_FUSION_CORRECTION_REPLACE_ABSOLUTE_ENABLE = 0;
int TAG_POSE_PRIOR_FUSION_CORRECTION_OUTPUT_ENABLE = 1;
int TAG_POSE_PRIOR_FUSION_CORRECTION_NEAREST_ENABLE = 0;
double TAG_POSE_PRIOR_FUSION_CORRECTION_NEAREST_MAX_DT = 0.080;
int TAG_POSE_PRIOR_FUSION_CORRECTION_RAW_PRIOR_ENABLE = 0;
int TAG_POSE_PRIOR_FUSION_POSITION_ENABLE = 0;
int TAG_POSE_PRIOR_FUSION_POSITION_OUTPUT_ENABLE = 1;
int TAG_POSE_PRIOR_FUSION_POSITION_VIO_ANCHOR_ENABLE = 0;
double TAG_POSE_PRIOR_FUSION_POSITION_TAG_SIGMA = 0.001;
double TAG_POSE_PRIOR_FUSION_POSITION_ANCHOR_SIGMA = 0.003;
double TAG_POSE_PRIOR_FUSION_POSITION_VIO_SIGMA = 0.200;
double TAG_POSE_PRIOR_FUSION_POSITION_RELATIVE_SIGMA = 0.010;
double TAG_POSE_PRIOR_FUSION_POSITION_RELATIVE_MAX_DT = 0.20;
double TAG_POSE_PRIOR_FUSION_POSITION_RELATIVE_MAX_STEP = 0.080;
double TAG_POSE_PRIOR_FUSION_CORRECTION_TAG_SIGMA = 0.001;
double TAG_POSE_PRIOR_FUSION_CORRECTION_ZERO_SIGMA = 0.500;
double TAG_POSE_PRIOR_FUSION_CORRECTION_SMOOTH_SIGMA = 0.020;
double TAG_POSE_PRIOR_FUSION_CORRECTION_SMOOTH_MAX_DT = 0.12;
double TAG_POSE_PRIOR_FUSION_CORRECTION_MAX_ABS = 0.0;
int TAG_POSE_PRIOR_FUSION_CORRECTION_VELOCITY_ENABLE = 0;
double TAG_POSE_PRIOR_FUSION_CORRECTION_VELOCITY_MAX_DT = 0.20;
double TAG_POSE_PRIOR_FUSION_CORRECTION_VELOCITY_POSITION_SIGMA = 0.003;
double TAG_POSE_PRIOR_FUSION_CORRECTION_VELOCITY_SIGMA = 0.050;
double TAG_POSE_PRIOR_FUSION_CORRECTION_VELOCITY_ZERO_SIGMA = 1.000;
double TAG_POSE_PRIOR_FUSION_CORRECTION_VELOCITY_MAX_ABS = 0.0;
int TAG_POSE_PRIOR_MOTION_ENABLE = 0;
double TAG_POSE_PRIOR_MOTION_MAX_DT = 0.12;
double TAG_POSE_PRIOR_MOTION_POSITION_SIGMA = 0.002;
double TAG_POSE_PRIOR_MOTION_VELOCITY_SIGMA = 0.050;
int TAG_POSE_PRIOR_VELOCITY_ENABLE = 0;
double TAG_POSE_PRIOR_VELOCITY_MAX_DT = 0.12;
double TAG_POSE_PRIOR_VELOCITY_SIGMA = 0.050;
int TAG_POSE_PRIOR_BRIDGE_ENABLE = 0;
double TAG_POSE_PRIOR_BRIDGE_MAX_GAP = 1.50;
double TAG_POSE_PRIOR_BRIDGE_POSITION_SIGMA = 0.001;
double TAG_POSE_PRIOR_BRIDGE_SHAPE_WEIGHT = 1.0;
int TAG_POSE_PRIOR_CARRY_ENABLE = 0;
double TAG_POSE_PRIOR_CARRY_MAX_GAP = 1.50;
double TAG_POSE_PRIOR_CARRY_POSITION_SIGMA = 0.001;
int TAG_POSE_PRIOR_NORMALIZED_WEIGHT_ENABLE = 0;
int TAG_POSE_PRIOR_NORMALIZED_SCALE_VISUAL_ENABLE = 1;
int TAG_POSE_PRIOR_NORMALIZED_SCALE_IMU_ENABLE = 0;
double TAG_POSE_PRIOR_NORMALIZED_TAG_GAIN = 9.0;
double TAG_POSE_PRIOR_NORMALIZED_VIO_CONFIDENCE = 1.0;
double TAG_POSE_PRIOR_NORMALIZED_REFERENCE_TAG_WEIGHT = 0.50;
double TAG_POSE_PRIOR_NORMALIZED_MIN_TAG_WEIGHT = 0.05;
double TAG_POSE_PRIOR_NORMALIZED_MIN_VIO_WEIGHT = 0.05;
double TAG_POSE_PRIOR_VISUAL_WEIGHT_SCALE = 1.0;
double TAG_POSE_PRIOR_IMU_WEIGHT_SCALE = 1.0;
double TAG_POSE_PRIOR_MARGINALIZATION_WEIGHT_SCALE = 1.0;
int TAG_POSE_PRIOR_OUTPUT_FRAME_LAG = 0;
double TAG_POSE_PRIOR_OUTPUT_DELAY = 0.0;
double TAG_POSE_PRIOR_OUTPUT_TIME_OFFSET = 0.0;
int TAG_POSE_PRIOR_OUTPUT_DEDUPLICATE_ENABLE = 1;
int TAG_POSE_PRIOR_DIRECT_OUTPUT = 0;
int TAG_POSE_PRIOR_DIRECT_RELAY_OUTPUT = 0;
double TAG_POSE_PRIOR_DIRECT_OUTPUT_TIME_OFFSET = 0.0;
int TAG_POSE_PRIOR_EXTERNAL_FUSER_OUTPUT = 0;
int TAG_POSE_PRIOR_OUTPUT_CORRECTION_ENABLE = 0;
double TAG_POSE_PRIOR_OUTPUT_CORRECTION_ALPHA = 1.0;
double TAG_POSE_PRIOR_OUTPUT_CORRECTION_MAX_MAP_JUMP = 0.0;
double TAG_POSE_PRIOR_OUTPUT_CORRECTION_REFERENCE_ALPHA = 0.05;
int TAG_POSE_PRIOR_VINS_INFORMED_OUTPUT_ENABLE = 0;
double TAG_POSE_PRIOR_VINS_INFORMED_WINDOW = 0.50;
double TAG_POSE_PRIOR_VINS_INFORMED_POSITION_THRESHOLD = 0.10;
int TAG_POSE_PRIOR_VINS_INFORMED_MIN_SAMPLES = 5;
double TAG_POSE_PRIOR_VINS_INFORMED_FIT_WINDOW = 120.0;
int TAG_POSE_PRIOR_VINS_INFORMED_MIN_PAIRS = 20;
double TAG_POSE_PRIOR_VINS_INFORMED_CONSISTENCY_THRESHOLD = 0.060;
double TAG_POSE_PRIOR_VINS_INFORMED_MIN_KEEP_RATIO = 0.0;
double TAG_POSE_PRIOR_VINS_INFORMED_MAX_FIT_RMSE_FOR_GATE = 0.0;
double TAG_POSE_PRIOR_VINS_INFORMED_INTERP_MAX_SUPPORT = 0.050;

std::string configPath;

template <typename T>
T readParam(ros::NodeHandle &n, std::string name)
{
    T ans;
    if (n.getParam(name, ans))
    {
        ROS_INFO_STREAM("Loaded " << name << ": " << ans);
    }
    else
    {
        ROS_ERROR_STREAM("Failed to load " << name);
        n.shutdown();
    }
    return ans;
}

void readParameters(std::string config_file)
{
    /*
    FILE *fh = fopen(config_file.c_str(),"r");
    if(fh == NULL){
        ROS_WARN("config_file dosen't exist; wrong config_file path");
        ROS_BREAK();
        return;          
    }
    fclose(fh);*/

    cv::FileStorage fsSettings;
    try {
        fsSettings.open(config_file.c_str(), cv::FileStorage::READ);
    } catch(cv::Exception ex) {
        std::cerr << "ERROR:" << ex.what() << " Can't open config file" << std::endl;
    }
    if(!fsSettings.isOpened())
    {
        std::cerr << "ERROR: Wrong path to settings" << std::endl;
    }

    fsSettings["image0_topic"] >> IMAGE0_TOPIC;
    fsSettings["image1_topic"] >> IMAGE1_TOPIC;

    fsSettings["compressed_image0_topic"] >> COMP_IMAGE0_TOPIC;
    fsSettings["compressed_image1_topic"] >> COMP_IMAGE1_TOPIC;
    IS_COMP_IMAGES = fsSettings["is_compressed_images"];
    MAX_CNT = fsSettings["max_cnt"];
    TOP_PTS_CNT = fsSettings["top_cnt"];
    SIDE_PTS_CNT = fsSettings["side_cnt"];
    MAX_SOLVE_CNT = fsSettings["max_solve_cnt"];
    MIN_DIST = fsSettings["min_dist"];
    USE_ORB = fsSettings["use_orb"];
    const cv::FileNode line_plane_enable_node = fsSettings["line_plane_feature_enable"];
    LINE_PLANE_FEATURE_ENABLE =
        line_plane_enable_node.empty() ? 0 : static_cast<int>(line_plane_enable_node);
    const cv::FileNode line_plane_balance_node = fsSettings["line_plane_balance_enable"];
    LINE_PLANE_BALANCE_ENABLE =
        line_plane_balance_node.empty() ? 0 : static_cast<int>(line_plane_balance_node);
    const cv::FileNode line_plane_after_init_node = fsSettings["line_plane_after_init_only"];
    LINE_PLANE_AFTER_INIT_ONLY =
        line_plane_after_init_node.empty() ? 1 : static_cast<int>(line_plane_after_init_node);
    const cv::FileNode line_plane_top_node = fsSettings["line_plane_top_extra_cnt"];
    LINE_PLANE_TOP_EXTRA_CNT =
        line_plane_top_node.empty() ? 0 : static_cast<int>(line_plane_top_node);
    const cv::FileNode line_plane_side_node = fsSettings["line_plane_side_extra_cnt"];
    LINE_PLANE_SIDE_EXTRA_CNT =
        line_plane_side_node.empty() ? 0 : static_cast<int>(line_plane_side_node);
    const cv::FileNode line_plane_min_len_node = fsSettings["line_plane_min_length_px"];
    LINE_PLANE_MIN_LENGTH_PX =
        line_plane_min_len_node.empty() ? 35.0 : static_cast<double>(line_plane_min_len_node);
    const cv::FileNode line_plane_step_node = fsSettings["line_plane_sample_step_px"];
    LINE_PLANE_SAMPLE_STEP_PX =
        line_plane_step_node.empty() ? 18.0 : static_cast<double>(line_plane_step_node);
    const cv::FileNode line_plane_min_dist_node = fsSettings["line_plane_min_dist"];
    LINE_PLANE_MIN_DIST =
        line_plane_min_dist_node.empty() ? std::max(8, MIN_DIST) : static_cast<int>(line_plane_min_dist_node);
    const cv::FileNode line_plane_top_rows_node = fsSettings["line_plane_top_grid_rows"];
    LINE_PLANE_TOP_GRID_ROWS =
        line_plane_top_rows_node.empty() ? 2 : static_cast<int>(line_plane_top_rows_node);
    const cv::FileNode line_plane_side_rows_node = fsSettings["line_plane_side_grid_rows"];
    LINE_PLANE_SIDE_GRID_ROWS =
        line_plane_side_rows_node.empty() ? 2 : static_cast<int>(line_plane_side_rows_node);
    const cv::FileNode line_plane_lack_ratio_node = fsSettings["line_plane_min_lack_ratio"];
    LINE_PLANE_MIN_LACK_RATIO =
        line_plane_lack_ratio_node.empty() ? 0.25 : static_cast<double>(line_plane_lack_ratio_node);
    const cv::FileNode line_plane_endpoint_radius_node =
        fsSettings["line_plane_endpoint_radius_px"];
    LINE_PLANE_ENDPOINT_RADIUS_PX =
        line_plane_endpoint_radius_node.empty() ? 8 : static_cast<int>(line_plane_endpoint_radius_node);
    const cv::FileNode line_plane_intersection_node =
        fsSettings["line_plane_intersection_enable"];
    LINE_PLANE_INTERSECTION_ENABLE =
        line_plane_intersection_node.empty() ? 1 : static_cast<int>(line_plane_intersection_node);
    const cv::FileNode line_plane_angle_node =
        fsSettings["line_plane_min_intersection_angle_deg"];
    LINE_PLANE_MIN_INTERSECTION_ANGLE_DEG =
        line_plane_angle_node.empty() ? 20.0 : static_cast<double>(line_plane_angle_node);
    LINE_PLANE_TOP_EXTRA_CNT = std::max(0, LINE_PLANE_TOP_EXTRA_CNT);
    LINE_PLANE_BALANCE_ENABLE = LINE_PLANE_BALANCE_ENABLE ? 1 : 0;
    LINE_PLANE_AFTER_INIT_ONLY = LINE_PLANE_AFTER_INIT_ONLY ? 1 : 0;
    LINE_PLANE_SIDE_EXTRA_CNT = std::max(0, LINE_PLANE_SIDE_EXTRA_CNT);
    LINE_PLANE_MIN_LENGTH_PX = std::max(5.0, LINE_PLANE_MIN_LENGTH_PX);
    LINE_PLANE_SAMPLE_STEP_PX = std::max(4.0, LINE_PLANE_SAMPLE_STEP_PX);
    LINE_PLANE_MIN_DIST = std::max(1, LINE_PLANE_MIN_DIST);
    LINE_PLANE_TOP_GRID_ROWS = std::max(1, LINE_PLANE_TOP_GRID_ROWS);
    LINE_PLANE_SIDE_GRID_ROWS = std::max(1, LINE_PLANE_SIDE_GRID_ROWS);
    LINE_PLANE_MIN_LACK_RATIO =
        std::max(0.0, std::min(1.0, LINE_PLANE_MIN_LACK_RATIO));
    LINE_PLANE_ENDPOINT_RADIUS_PX = std::max(2, LINE_PLANE_ENDPOINT_RADIUS_PX);
    LINE_PLANE_INTERSECTION_ENABLE = LINE_PLANE_INTERSECTION_ENABLE ? 1 : 0;
    LINE_PLANE_MIN_INTERSECTION_ANGLE_DEG =
        std::max(5.0, std::min(85.0, LINE_PLANE_MIN_INTERSECTION_ANGLE_DEG));

    const cv::FileNode notag_planar_node = fsSettings["notag_planar_prior_enable"];
    NOTAG_PLANAR_PRIOR_ENABLE =
        notag_planar_node.empty() ? 0 : static_cast<int>(notag_planar_node);
    const cv::FileNode notag_planar_z_node = fsSettings["notag_planar_z_sigma"];
    NOTAG_PLANAR_Z_SIGMA =
        notag_planar_z_node.empty() ? 0.05 : static_cast<double>(notag_planar_z_node);
    const cv::FileNode notag_planar_up_node = fsSettings["notag_planar_up_sigma"];
    NOTAG_PLANAR_UP_SIGMA =
        notag_planar_up_node.empty() ? 0.08 : static_cast<double>(notag_planar_up_node);
    NOTAG_PLANAR_PRIOR_ENABLE = NOTAG_PLANAR_PRIOR_ENABLE ? 1 : 0;
    NOTAG_PLANAR_Z_SIGMA = std::max(1e-4, NOTAG_PLANAR_Z_SIGMA);
    NOTAG_PLANAR_UP_SIGMA = std::max(1e-4, NOTAG_PLANAR_UP_SIGMA);

    SHOW_TRACK = fsSettings["show_track"];
    FLOW_BACK = fsSettings["flow_back"];
    RGB_DEPTH_CLOUD = fsSettings["rgb_depth_cloud"];
    ENABLE_DEPTH = fsSettings["enable_depth"];
    ENABLE_DOWNSAMPLE = fsSettings["enable_downsample"];
    THRES_OUTLIER = fsSettings["thres_outlier"];
    triangulate_max_err = fsSettings["tri_max_err"];
    USE_GPU = fsSettings["use_gpu"];
#ifndef USE_CUDA
        if (USE_GPU) {
            std::cerr << "Must set USE_CUDA on in CMake to enable cuda!!!" << std::endl;
            exit(-1);
        }
#endif
    FISHEYE = fsSettings["is_fisheye"];
    FISHEYE_FOV = fsSettings["fisheye_fov"];
    USE_VXWORKS = fsSettings["use_vxworks"];
    enable_up_top = fsSettings["enable_up_top"];
    enable_up_side = fsSettings["enable_up_side"];
    enable_down_top = fsSettings["enable_down_top"];
    enable_down_side = fsSettings["enable_down_side"];
    enable_rear_side = fsSettings["enable_rear_side"];
    depth_estimate_baseline = fsSettings["depth_estimate_baseline"];
    ENABLE_PERF_OUTPUT = fsSettings["enable_perf_output"];

    IMU_FREQ = fsSettings["imu_freq"];
    IMAGE_FREQ = fsSettings["image_freq"];
    WARN_IMU_DURATION = fsSettings["warn_imu_duration"];
    PUB_FLATTEN = fsSettings["pub_flatten"];
    FLATTEN_COLOR = fsSettings["flatten_color"];
    USE_IMU = fsSettings["imu"];
    PUB_FLATTEN_FREQ = fsSettings["pub_flatten_freq"];
    if (PUB_FLATTEN_FREQ == 0) {
        PUB_FLATTEN_FREQ = 10;
    }
    const cv::FileNode vio_stride_node = fsSettings["vio_input_frame_stride"];
    VIO_INPUT_FRAME_STRIDE = vio_stride_node.empty() ? 2 : static_cast<int>(vio_stride_node);
    if (VIO_INPUT_FRAME_STRIDE < 1)
    {
        ROS_WARN("Invalid vio_input_frame_stride=%d, using default stride 2", VIO_INPUT_FRAME_STRIDE);
        VIO_INPUT_FRAME_STRIDE = 2;
    }
    const cv::FileNode vio_phase_node = fsSettings["vio_input_frame_phase"];
    VIO_INPUT_FRAME_PHASE = vio_phase_node.empty() ? 0 : static_cast<int>(vio_phase_node);
    if (VIO_INPUT_FRAME_PHASE < 0 || VIO_INPUT_FRAME_PHASE >= VIO_INPUT_FRAME_STRIDE)
    {
        ROS_WARN("Invalid vio_input_frame_phase=%d for stride=%d, using default phase 0",
                 VIO_INPUT_FRAME_PHASE, VIO_INPUT_FRAME_STRIDE);
        VIO_INPUT_FRAME_PHASE = 0;
    }
    const cv::FileNode tag_disabled_backend_node = fsSettings["tag_disabled_vins_only_backend"];
    TAG_DISABLED_VINS_ONLY_BACKEND =
        tag_disabled_backend_node.empty() ? 0 : static_cast<int>(tag_disabled_backend_node);

    const cv::FileNode enable_tags_node = fsSettings["enable_tags"];
    ENABLE_TAGS = enable_tags_node.empty() ? 0 : static_cast<int>(enable_tags_node);
    if (ENABLE_TAGS)
    {
        fsSettings["tag_map_file"] >> TAG_MAP_FILE;
        fsSettings["tag_map_output"] >> TAG_MAP_OUTPUT;
        fsSettings["tag_detection_topic"] >> TAG_DETECTION_TOPIC;
        fsSettings["tag_map_frame"] >> TAG_MAP_FRAME;
        fsSettings["tag_vio_frame"] >> TAG_VIO_FRAME;

        const cv::FileNode refine_node = fsSettings["tag_refine_map"];
        if (!refine_node.empty()) TAG_REFINE_MAP = static_cast<int>(refine_node);
        const cv::FileNode fix_alignment_node = fsSettings["tag_fix_map_alignment_after_init"];
        if (!fix_alignment_node.empty())
            TAG_FIX_MAP_ALIGNMENT_AFTER_INIT = static_cast<int>(fix_alignment_node);
        const cv::FileNode sync_node = fsSettings["tag_sync_tolerance"];
        if (!sync_node.empty()) TAG_SYNC_TOLERANCE = static_cast<double>(sync_node);
        const cv::FileNode wait_node = fsSettings["tag_wait_timeout"];
        if (!wait_node.empty()) TAG_WAIT_TIMEOUT = static_cast<double>(wait_node);
        const cv::FileNode sigma_node = fsSettings["tag_default_corner_sigma_px"];
        if (!sigma_node.empty()) TAG_DEFAULT_CORNER_SIGMA_PX = static_cast<double>(sigma_node);
        const cv::FileNode factor_mode_node = fsSettings["tag_factor_mode"];
        if (!factor_mode_node.empty()) factor_mode_node >> TAG_FACTOR_MODE;
        const cv::FileNode center_sigma_node = fsSettings["tag_center_sigma_deg"];
        if (!center_sigma_node.empty()) TAG_CENTER_SIGMA = static_cast<double>(center_sigma_node) * M_PI / 180.0;
        const cv::FileNode huber_node = fsSettings["tag_huber_delta"];
        if (!huber_node.empty()) TAG_HUBER_DELTA = static_cast<double>(huber_node);
        const cv::FileNode angle_node = fsSettings["tag_outlier_angle_deg"];
        if (!angle_node.empty()) TAG_OUTLIER_ANGLE = static_cast<double>(angle_node) * M_PI / 180.0;
        const cv::FileNode margin_node = fsSettings["tag_min_decision_margin"];
        if (!margin_node.empty()) TAG_MIN_DECISION_MARGIN = static_cast<double>(margin_node);
        const cv::FileNode hamming_node = fsSettings["tag_max_hamming"];
        if (!hamming_node.empty()) TAG_MAX_HAMMING = static_cast<int>(hamming_node);
        const cv::FileNode edge_node = fsSettings["tag_min_edge_px"];
        if (!edge_node.empty()) TAG_MIN_EDGE_PX = static_cast<double>(edge_node);
        const cv::FileNode min_ray_z_node = fsSettings["tag_min_ray_z"];
        if (!min_ray_z_node.empty()) TAG_MIN_RAY_Z = static_cast<double>(min_ray_z_node);
        const cv::FileNode autosave_node = fsSettings["tag_autosave_every_n_solves"];
        if (!autosave_node.empty()) TAG_AUTOSAVE_EVERY_N_SOLVES = static_cast<int>(autosave_node);
        const cv::FileNode robust_init_node = fsSettings["tag_alignment_robust_init"];
        if (!robust_init_node.empty()) TAG_ALIGNMENT_ROBUST_INIT = static_cast<int>(robust_init_node);
        const cv::FileNode min_residuals_node = fsSettings["tag_alignment_min_residuals"];
        if (!min_residuals_node.empty()) TAG_ALIGNMENT_MIN_RESIDUALS = static_cast<int>(min_residuals_node);
        const cv::FileNode min_tags_node = fsSettings["tag_alignment_min_tags"];
        if (!min_tags_node.empty()) TAG_ALIGNMENT_MIN_TAGS = static_cast<int>(min_tags_node);
        const cv::FileNode init_gate_node = fsSettings["tag_alignment_init_gate_deg"];
        if (!init_gate_node.empty()) TAG_ALIGNMENT_INIT_GATE = static_cast<double>(init_gate_node) * M_PI / 180.0;
        const cv::FileNode median_gate_node = fsSettings["tag_alignment_median_gate_deg"];
        if (!median_gate_node.empty()) TAG_ALIGNMENT_MEDIAN_GATE = static_cast<double>(median_gate_node) * M_PI / 180.0;
        const cv::FileNode p90_gate_node = fsSettings["tag_alignment_p90_gate_deg"];
        if (!p90_gate_node.empty()) TAG_ALIGNMENT_P90_GATE = static_cast<double>(p90_gate_node) * M_PI / 180.0;
        const cv::FileNode pose_prior_enable_node = fsSettings["tag_pose_prior_enable"];
        if (!pose_prior_enable_node.empty())
            TAG_POSE_PRIOR_ENABLE = static_cast<int>(pose_prior_enable_node);
        const cv::FileNode pose_prior_topic_node = fsSettings["tag_pose_prior_topic"];
        if (!pose_prior_topic_node.empty()) pose_prior_topic_node >> TAG_POSE_PRIOR_TOPIC;
        const cv::FileNode pose_prior_factor_mode_node =
            fsSettings["tag_pose_prior_factor_mode"];
        if (!pose_prior_factor_mode_node.empty())
            pose_prior_factor_mode_node >> TAG_POSE_PRIOR_FACTOR_MODE;
        const cv::FileNode pose_prior_sync_node = fsSettings["tag_pose_prior_sync_tolerance"];
        if (!pose_prior_sync_node.empty())
            TAG_POSE_PRIOR_SYNC_TOLERANCE = static_cast<double>(pose_prior_sync_node);
        const cv::FileNode pose_prior_input_time_offset_node =
            fsSettings["tag_pose_prior_input_time_offset_s"];
        if (!pose_prior_input_time_offset_node.empty())
            TAG_POSE_PRIOR_INPUT_TIME_OFFSET =
                static_cast<double>(pose_prior_input_time_offset_node);
        const cv::FileNode pose_prior_interpolate_node =
            fsSettings["tag_pose_prior_interpolate_enable"];
        if (!pose_prior_interpolate_node.empty())
            TAG_POSE_PRIOR_INTERPOLATE_ENABLE =
                static_cast<int>(pose_prior_interpolate_node);
        const cv::FileNode pose_prior_interpolation_support_node =
            fsSettings["tag_pose_prior_interpolation_max_support_s"];
        if (!pose_prior_interpolation_support_node.empty())
            TAG_POSE_PRIOR_INTERPOLATION_MAX_SUPPORT =
                static_cast<double>(pose_prior_interpolation_support_node);
        else
            TAG_POSE_PRIOR_INTERPOLATION_MAX_SUPPORT =
                TAG_POSE_PRIOR_SYNC_TOLERANCE;
        const cv::FileNode pose_prior_pos_sigma_node = fsSettings["tag_pose_prior_position_sigma_m"];
        if (!pose_prior_pos_sigma_node.empty())
            TAG_POSE_PRIOR_POSITION_SIGMA = static_cast<double>(pose_prior_pos_sigma_node);
        const cv::FileNode pose_prior_rot_sigma_node = fsSettings["tag_pose_prior_rotation_sigma_deg"];
        if (!pose_prior_rot_sigma_node.empty())
            TAG_POSE_PRIOR_ROTATION_SIGMA =
                static_cast<double>(pose_prior_rot_sigma_node) * M_PI / 180.0;
        const cv::FileNode pose_prior_body_translation_node =
            fsSettings["tag_pose_prior_body_translation_m"];
        if (!pose_prior_body_translation_node.empty() &&
            pose_prior_body_translation_node.isSeq() &&
            pose_prior_body_translation_node.size() >= 3)
        {
            TAG_POSE_PRIOR_BODY_TRANSLATION =
                Eigen::Vector3d(
                    static_cast<double>(pose_prior_body_translation_node[0]),
                    static_cast<double>(pose_prior_body_translation_node[1]),
                    static_cast<double>(pose_prior_body_translation_node[2]));
        }
        const cv::FileNode pose_prior_use_message_covariance_node =
            fsSettings["tag_pose_prior_use_message_covariance"];
        if (!pose_prior_use_message_covariance_node.empty())
            TAG_POSE_PRIOR_USE_MESSAGE_COVARIANCE =
                static_cast<int>(pose_prior_use_message_covariance_node);
        const cv::FileNode pose_prior_huber_node = fsSettings["tag_pose_prior_huber_delta"];
        if (!pose_prior_huber_node.empty())
            TAG_POSE_PRIOR_HUBER_DELTA = static_cast<double>(pose_prior_huber_node);
        const cv::FileNode pose_prior_trans_gate_node =
            fsSettings["tag_pose_prior_max_translation_error_m"];
        if (!pose_prior_trans_gate_node.empty())
            TAG_POSE_PRIOR_MAX_TRANSLATION_ERROR =
                static_cast<double>(pose_prior_trans_gate_node);
        const cv::FileNode pose_prior_rot_gate_node =
            fsSettings["tag_pose_prior_max_rotation_error_deg"];
        if (!pose_prior_rot_gate_node.empty())
            TAG_POSE_PRIOR_MAX_ROTATION_ERROR =
                static_cast<double>(pose_prior_rot_gate_node) * M_PI / 180.0;
        const cv::FileNode pose_prior_alignment_position_only_node =
            fsSettings["tag_pose_prior_alignment_position_only_enable"];
        if (!pose_prior_alignment_position_only_node.empty())
            TAG_POSE_PRIOR_ALIGNMENT_POSITION_ONLY_ENABLE =
                static_cast<int>(pose_prior_alignment_position_only_node);
        const cv::FileNode pose_prior_alignment_position_only_min_pairs_node =
            fsSettings["tag_pose_prior_alignment_position_only_min_pairs"];
        if (!pose_prior_alignment_position_only_min_pairs_node.empty())
            TAG_POSE_PRIOR_ALIGNMENT_POSITION_ONLY_MIN_PAIRS =
                static_cast<int>(pose_prior_alignment_position_only_min_pairs_node);
        const cv::FileNode pose_prior_alignment_position_only_max_pair_error_node =
            fsSettings["tag_pose_prior_alignment_position_only_max_pair_error_m"];
        if (!pose_prior_alignment_position_only_max_pair_error_node.empty())
            TAG_POSE_PRIOR_ALIGNMENT_POSITION_ONLY_MAX_PAIR_ERROR =
                static_cast<double>(pose_prior_alignment_position_only_max_pair_error_node);
        const cv::FileNode pose_prior_confidence_node =
            fsSettings["tag_pose_prior_confidence_enable"];
        if (!pose_prior_confidence_node.empty())
            TAG_POSE_PRIOR_CONFIDENCE_ENABLE =
                static_cast<int>(pose_prior_confidence_node);
        const cv::FileNode pose_prior_self_confidence_node =
            fsSettings["tag_pose_prior_self_confidence_enable"];
        if (!pose_prior_self_confidence_node.empty())
            TAG_POSE_PRIOR_SELF_CONFIDENCE_ENABLE =
                static_cast<int>(pose_prior_self_confidence_node);
        const cv::FileNode pose_prior_covariance_confidence_node =
            fsSettings["tag_pose_prior_covariance_confidence_enable"];
        if (!pose_prior_covariance_confidence_node.empty())
            TAG_POSE_PRIOR_COVARIANCE_CONFIDENCE_ENABLE =
                static_cast<int>(pose_prior_covariance_confidence_node);
        const cv::FileNode pose_prior_temporal_confidence_node =
            fsSettings["tag_pose_prior_temporal_confidence_enable"];
        if (!pose_prior_temporal_confidence_node.empty())
            TAG_POSE_PRIOR_TEMPORAL_CONFIDENCE_ENABLE =
                static_cast<int>(pose_prior_temporal_confidence_node);
        const cv::FileNode pose_prior_temporal_model_node =
            fsSettings["tag_pose_prior_temporal_model"];
        if (!pose_prior_temporal_model_node.empty())
            pose_prior_temporal_model_node >> TAG_POSE_PRIOR_TEMPORAL_MODEL;
        const cv::FileNode pose_prior_temporal_window_node =
            fsSettings["tag_pose_prior_temporal_window_s"];
        if (!pose_prior_temporal_window_node.empty())
            TAG_POSE_PRIOR_TEMPORAL_WINDOW =
                static_cast<double>(pose_prior_temporal_window_node);
        const cv::FileNode pose_prior_temporal_threshold_node =
            fsSettings["tag_pose_prior_temporal_threshold_m"];
        if (!pose_prior_temporal_threshold_node.empty())
            TAG_POSE_PRIOR_TEMPORAL_THRESHOLD =
                static_cast<double>(pose_prior_temporal_threshold_node);
        const cv::FileNode pose_prior_temporal_min_samples_node =
            fsSettings["tag_pose_prior_temporal_min_samples"];
        if (!pose_prior_temporal_min_samples_node.empty())
            TAG_POSE_PRIOR_TEMPORAL_MIN_SAMPLES =
                static_cast<int>(pose_prior_temporal_min_samples_node);
        const cv::FileNode pose_prior_temporal_hard_reject_node =
            fsSettings["tag_pose_prior_temporal_hard_reject_enable"];
        if (!pose_prior_temporal_hard_reject_node.empty())
            TAG_POSE_PRIOR_TEMPORAL_HARD_REJECT_ENABLE =
                static_cast<int>(pose_prior_temporal_hard_reject_node);
        const cv::FileNode pose_prior_temporal_hard_reject_threshold_node =
            fsSettings["tag_pose_prior_temporal_hard_reject_threshold_m"];
        if (!pose_prior_temporal_hard_reject_threshold_node.empty())
            TAG_POSE_PRIOR_TEMPORAL_HARD_REJECT_THRESHOLD =
                static_cast<double>(
                    pose_prior_temporal_hard_reject_threshold_node);
        const cv::FileNode pose_prior_vio_consistency_node =
            fsSettings["tag_pose_prior_vio_consistency_enable"];
        if (!pose_prior_vio_consistency_node.empty())
            TAG_POSE_PRIOR_VIO_CONSISTENCY_ENABLE =
                static_cast<int>(pose_prior_vio_consistency_node);
        const cv::FileNode pose_prior_vio_min_window_node =
            fsSettings["tag_pose_prior_vio_consistency_min_window_frames"];
        if (!pose_prior_vio_min_window_node.empty())
            TAG_POSE_PRIOR_VIO_CONSISTENCY_MIN_WINDOW_FRAMES =
                static_cast<int>(pose_prior_vio_min_window_node);
        const cv::FileNode pose_prior_soft_gate_node =
            fsSettings["tag_pose_prior_soft_gate_enable"];
        if (!pose_prior_soft_gate_node.empty())
            TAG_POSE_PRIOR_SOFT_GATE_ENABLE =
                static_cast<int>(pose_prior_soft_gate_node);
        const cv::FileNode pose_prior_soft_translation_node =
            fsSettings["tag_pose_prior_soft_translation_threshold_m"];
        if (!pose_prior_soft_translation_node.empty())
            TAG_POSE_PRIOR_SOFT_TRANSLATION_THRESHOLD =
                static_cast<double>(pose_prior_soft_translation_node);
        const cv::FileNode pose_prior_soft_rotation_node =
            fsSettings["tag_pose_prior_soft_rotation_threshold_deg"];
        if (!pose_prior_soft_rotation_node.empty())
            TAG_POSE_PRIOR_SOFT_ROTATION_THRESHOLD =
                static_cast<double>(pose_prior_soft_rotation_node) * M_PI / 180.0;
        const cv::FileNode pose_prior_max_sigma_scale_node =
            fsSettings["tag_pose_prior_max_sigma_scale"];
        if (!pose_prior_max_sigma_scale_node.empty())
            TAG_POSE_PRIOR_MAX_SIGMA_SCALE =
                static_cast<double>(pose_prior_max_sigma_scale_node);
        const cv::FileNode pose_prior_hard_reject_translation_node =
            fsSettings["tag_pose_prior_confidence_hard_reject_translation_error_m"];
        if (!pose_prior_hard_reject_translation_node.empty())
            TAG_POSE_PRIOR_CONFIDENCE_HARD_REJECT_TRANSLATION =
                static_cast<double>(pose_prior_hard_reject_translation_node);
        const cv::FileNode pose_prior_hard_reject_rotation_node =
            fsSettings["tag_pose_prior_confidence_hard_reject_rotation_error_deg"];
        if (!pose_prior_hard_reject_rotation_node.empty())
            TAG_POSE_PRIOR_CONFIDENCE_HARD_REJECT_ROTATION =
                static_cast<double>(pose_prior_hard_reject_rotation_node) * M_PI / 180.0;
        const cv::FileNode pose_prior_health_log_enable_node =
            fsSettings["tag_pose_prior_health_log_enable"];
        if (!pose_prior_health_log_enable_node.empty())
            TAG_POSE_PRIOR_HEALTH_LOG_ENABLE =
                static_cast<int>(pose_prior_health_log_enable_node);
        const cv::FileNode pose_prior_health_log_path_node =
            fsSettings["tag_pose_prior_health_log_path"];
        if (!pose_prior_health_log_path_node.empty())
            pose_prior_health_log_path_node >> TAG_POSE_PRIOR_HEALTH_LOG_PATH;
        const cv::FileNode pose_prior_seed_enable_node =
            fsSettings["tag_pose_prior_seed_enable"];
        if (!pose_prior_seed_enable_node.empty())
            TAG_POSE_PRIOR_SEED_ENABLE =
                static_cast<int>(pose_prior_seed_enable_node);
        const cv::FileNode pose_prior_seed_alpha_node =
            fsSettings["tag_pose_prior_seed_alpha"];
        if (!pose_prior_seed_alpha_node.empty())
            TAG_POSE_PRIOR_SEED_ALPHA =
                static_cast<double>(pose_prior_seed_alpha_node);
        const cv::FileNode pose_prior_seed_rotation_alpha_node =
            fsSettings["tag_pose_prior_seed_rotation_alpha"];
        if (!pose_prior_seed_rotation_alpha_node.empty())
            TAG_POSE_PRIOR_SEED_ROTATION_ALPHA =
                static_cast<double>(pose_prior_seed_rotation_alpha_node);
        const cv::FileNode pose_prior_map_refine_enable_node =
            fsSettings["tag_pose_prior_map_alignment_refine_enable"];
        if (!pose_prior_map_refine_enable_node.empty())
            TAG_POSE_PRIOR_MAP_ALIGNMENT_REFINE_ENABLE =
                static_cast<int>(pose_prior_map_refine_enable_node);
        const cv::FileNode pose_prior_map_refine_min_pairs_node =
            fsSettings["tag_pose_prior_map_alignment_refine_min_pairs"];
        if (!pose_prior_map_refine_min_pairs_node.empty())
            TAG_POSE_PRIOR_MAP_ALIGNMENT_REFINE_MIN_PAIRS =
                static_cast<int>(pose_prior_map_refine_min_pairs_node);
        const cv::FileNode pose_prior_map_refine_max_pair_error_node =
            fsSettings["tag_pose_prior_map_alignment_refine_max_pair_error_m"];
        if (!pose_prior_map_refine_max_pair_error_node.empty())
            TAG_POSE_PRIOR_MAP_ALIGNMENT_REFINE_MAX_PAIR_ERROR =
                static_cast<double>(pose_prior_map_refine_max_pair_error_node);
        const cv::FileNode pose_prior_map_refine_alpha_node =
            fsSettings["tag_pose_prior_map_alignment_refine_alpha"];
        if (!pose_prior_map_refine_alpha_node.empty())
            TAG_POSE_PRIOR_MAP_ALIGNMENT_REFINE_ALPHA =
                static_cast<double>(pose_prior_map_refine_alpha_node);
        const cv::FileNode pose_prior_map_refine_max_translation_step_node =
            fsSettings["tag_pose_prior_map_alignment_refine_max_translation_step_m"];
        if (!pose_prior_map_refine_max_translation_step_node.empty())
            TAG_POSE_PRIOR_MAP_ALIGNMENT_REFINE_MAX_TRANSLATION_STEP =
                static_cast<double>(pose_prior_map_refine_max_translation_step_node);
        const cv::FileNode pose_prior_map_refine_max_rotation_step_node =
            fsSettings["tag_pose_prior_map_alignment_refine_max_rotation_step_deg"];
        if (!pose_prior_map_refine_max_rotation_step_node.empty())
            TAG_POSE_PRIOR_MAP_ALIGNMENT_REFINE_MAX_ROTATION_STEP =
                static_cast<double>(pose_prior_map_refine_max_rotation_step_node) *
                M_PI / 180.0;
        const cv::FileNode pose_prior_state_correction_enable_node =
            fsSettings["tag_pose_prior_state_correction_enable"];
        if (!pose_prior_state_correction_enable_node.empty())
            TAG_POSE_PRIOR_STATE_CORRECTION_ENABLE =
                static_cast<int>(pose_prior_state_correction_enable_node);
        const cv::FileNode pose_prior_state_correction_scope_node =
            fsSettings["tag_pose_prior_state_correction_scope"];
        if (!pose_prior_state_correction_scope_node.empty())
            pose_prior_state_correction_scope_node >>
                TAG_POSE_PRIOR_STATE_CORRECTION_SCOPE;
        const cv::FileNode pose_prior_state_correction_alpha_node =
            fsSettings["tag_pose_prior_state_correction_alpha"];
        if (!pose_prior_state_correction_alpha_node.empty())
            TAG_POSE_PRIOR_STATE_CORRECTION_ALPHA =
                static_cast<double>(pose_prior_state_correction_alpha_node);
        const cv::FileNode pose_prior_state_correction_rotation_alpha_node =
            fsSettings["tag_pose_prior_state_correction_rotation_alpha"];
        if (!pose_prior_state_correction_rotation_alpha_node.empty())
            TAG_POSE_PRIOR_STATE_CORRECTION_ROTATION_ALPHA =
                static_cast<double>(pose_prior_state_correction_rotation_alpha_node);
        const cv::FileNode pose_prior_state_correction_max_translation_step_node =
            fsSettings["tag_pose_prior_state_correction_max_translation_step_m"];
        if (!pose_prior_state_correction_max_translation_step_node.empty())
            TAG_POSE_PRIOR_STATE_CORRECTION_MAX_TRANSLATION_STEP =
                static_cast<double>(pose_prior_state_correction_max_translation_step_node);
        const cv::FileNode pose_prior_state_correction_max_rotation_step_node =
            fsSettings["tag_pose_prior_state_correction_max_rotation_step_deg"];
        if (!pose_prior_state_correction_max_rotation_step_node.empty())
            TAG_POSE_PRIOR_STATE_CORRECTION_MAX_ROTATION_STEP =
                static_cast<double>(pose_prior_state_correction_max_rotation_step_node) *
                M_PI / 180.0;
        const cv::FileNode pose_prior_relative_enable_node =
            fsSettings["tag_pose_prior_relative_enable"];
        if (!pose_prior_relative_enable_node.empty())
            TAG_POSE_PRIOR_RELATIVE_ENABLE =
                static_cast<int>(pose_prior_relative_enable_node);
        const cv::FileNode pose_prior_relative_max_dt_node =
            fsSettings["tag_pose_prior_relative_max_dt_s"];
        if (!pose_prior_relative_max_dt_node.empty())
            TAG_POSE_PRIOR_RELATIVE_MAX_DT =
                static_cast<double>(pose_prior_relative_max_dt_node);
        const cv::FileNode pose_prior_relative_sigma_node =
            fsSettings["tag_pose_prior_relative_position_sigma_m"];
        if (!pose_prior_relative_sigma_node.empty())
            TAG_POSE_PRIOR_RELATIVE_POSITION_SIGMA =
                static_cast<double>(pose_prior_relative_sigma_node);
        const cv::FileNode pose_prior_fusion_correction_enable_node =
            fsSettings["tag_pose_prior_fusion_correction_enable"];
        if (!pose_prior_fusion_correction_enable_node.empty())
            TAG_POSE_PRIOR_FUSION_CORRECTION_ENABLE =
                static_cast<int>(pose_prior_fusion_correction_enable_node);
        const cv::FileNode pose_prior_fusion_correction_replace_node =
            fsSettings["tag_pose_prior_fusion_correction_replace_absolute_enable"];
        if (!pose_prior_fusion_correction_replace_node.empty())
            TAG_POSE_PRIOR_FUSION_CORRECTION_REPLACE_ABSOLUTE_ENABLE =
                static_cast<int>(pose_prior_fusion_correction_replace_node);
        const cv::FileNode pose_prior_fusion_correction_output_node =
            fsSettings["tag_pose_prior_fusion_correction_output_enable"];
        if (!pose_prior_fusion_correction_output_node.empty())
            TAG_POSE_PRIOR_FUSION_CORRECTION_OUTPUT_ENABLE =
                static_cast<int>(pose_prior_fusion_correction_output_node);
        const cv::FileNode pose_prior_fusion_correction_nearest_node =
            fsSettings["tag_pose_prior_fusion_correction_nearest_enable"];
        if (!pose_prior_fusion_correction_nearest_node.empty())
            TAG_POSE_PRIOR_FUSION_CORRECTION_NEAREST_ENABLE =
                static_cast<int>(pose_prior_fusion_correction_nearest_node);
        const cv::FileNode pose_prior_fusion_correction_nearest_dt_node =
            fsSettings["tag_pose_prior_fusion_correction_nearest_max_dt_s"];
        if (!pose_prior_fusion_correction_nearest_dt_node.empty())
            TAG_POSE_PRIOR_FUSION_CORRECTION_NEAREST_MAX_DT =
                static_cast<double>(pose_prior_fusion_correction_nearest_dt_node);
        const cv::FileNode pose_prior_fusion_correction_raw_prior_node =
            fsSettings["tag_pose_prior_fusion_correction_raw_prior_enable"];
        if (!pose_prior_fusion_correction_raw_prior_node.empty())
            TAG_POSE_PRIOR_FUSION_CORRECTION_RAW_PRIOR_ENABLE =
                static_cast<int>(pose_prior_fusion_correction_raw_prior_node);
        const cv::FileNode pose_prior_fusion_position_enable_node =
            fsSettings["tag_pose_prior_fusion_position_enable"];
        if (!pose_prior_fusion_position_enable_node.empty())
            TAG_POSE_PRIOR_FUSION_POSITION_ENABLE =
                static_cast<int>(pose_prior_fusion_position_enable_node);
        const cv::FileNode pose_prior_fusion_position_output_node =
            fsSettings["tag_pose_prior_fusion_position_output_enable"];
        if (!pose_prior_fusion_position_output_node.empty())
            TAG_POSE_PRIOR_FUSION_POSITION_OUTPUT_ENABLE =
                static_cast<int>(pose_prior_fusion_position_output_node);
        const cv::FileNode pose_prior_fusion_position_vio_anchor_node =
            fsSettings["tag_pose_prior_fusion_position_vio_anchor_enable"];
        if (!pose_prior_fusion_position_vio_anchor_node.empty())
            TAG_POSE_PRIOR_FUSION_POSITION_VIO_ANCHOR_ENABLE =
                static_cast<int>(pose_prior_fusion_position_vio_anchor_node);
        const cv::FileNode pose_prior_fusion_position_tag_sigma_node =
            fsSettings["tag_pose_prior_fusion_position_tag_sigma_m"];
        if (!pose_prior_fusion_position_tag_sigma_node.empty())
            TAG_POSE_PRIOR_FUSION_POSITION_TAG_SIGMA =
                static_cast<double>(pose_prior_fusion_position_tag_sigma_node);
        const cv::FileNode pose_prior_fusion_position_anchor_sigma_node =
            fsSettings["tag_pose_prior_fusion_position_anchor_sigma_m"];
        if (!pose_prior_fusion_position_anchor_sigma_node.empty())
            TAG_POSE_PRIOR_FUSION_POSITION_ANCHOR_SIGMA =
                static_cast<double>(
                    pose_prior_fusion_position_anchor_sigma_node);
        const cv::FileNode pose_prior_fusion_position_vio_sigma_node =
            fsSettings["tag_pose_prior_fusion_position_vio_sigma_m"];
        if (!pose_prior_fusion_position_vio_sigma_node.empty())
            TAG_POSE_PRIOR_FUSION_POSITION_VIO_SIGMA =
                static_cast<double>(pose_prior_fusion_position_vio_sigma_node);
        const cv::FileNode pose_prior_fusion_position_relative_sigma_node =
            fsSettings["tag_pose_prior_fusion_position_relative_sigma_m"];
        if (!pose_prior_fusion_position_relative_sigma_node.empty())
            TAG_POSE_PRIOR_FUSION_POSITION_RELATIVE_SIGMA =
                static_cast<double>(
                    pose_prior_fusion_position_relative_sigma_node);
        const cv::FileNode pose_prior_fusion_position_relative_dt_node =
            fsSettings["tag_pose_prior_fusion_position_relative_max_dt_s"];
        if (!pose_prior_fusion_position_relative_dt_node.empty())
            TAG_POSE_PRIOR_FUSION_POSITION_RELATIVE_MAX_DT =
                static_cast<double>(
                    pose_prior_fusion_position_relative_dt_node);
        const cv::FileNode pose_prior_fusion_position_relative_step_node =
            fsSettings["tag_pose_prior_fusion_position_relative_max_step_m"];
        if (!pose_prior_fusion_position_relative_step_node.empty())
            TAG_POSE_PRIOR_FUSION_POSITION_RELATIVE_MAX_STEP =
                static_cast<double>(
                    pose_prior_fusion_position_relative_step_node);
        const cv::FileNode pose_prior_fusion_correction_tag_sigma_node =
            fsSettings["tag_pose_prior_fusion_correction_tag_sigma_m"];
        if (!pose_prior_fusion_correction_tag_sigma_node.empty())
            TAG_POSE_PRIOR_FUSION_CORRECTION_TAG_SIGMA =
                static_cast<double>(pose_prior_fusion_correction_tag_sigma_node);
        const cv::FileNode pose_prior_fusion_correction_zero_sigma_node =
            fsSettings["tag_pose_prior_fusion_correction_zero_sigma_m"];
        if (!pose_prior_fusion_correction_zero_sigma_node.empty())
            TAG_POSE_PRIOR_FUSION_CORRECTION_ZERO_SIGMA =
                static_cast<double>(pose_prior_fusion_correction_zero_sigma_node);
        const cv::FileNode pose_prior_fusion_correction_smooth_sigma_node =
            fsSettings["tag_pose_prior_fusion_correction_smooth_sigma_m"];
        if (!pose_prior_fusion_correction_smooth_sigma_node.empty())
            TAG_POSE_PRIOR_FUSION_CORRECTION_SMOOTH_SIGMA =
                static_cast<double>(pose_prior_fusion_correction_smooth_sigma_node);
        const cv::FileNode pose_prior_fusion_correction_smooth_dt_node =
            fsSettings["tag_pose_prior_fusion_correction_smooth_max_dt_s"];
        if (!pose_prior_fusion_correction_smooth_dt_node.empty())
            TAG_POSE_PRIOR_FUSION_CORRECTION_SMOOTH_MAX_DT =
                static_cast<double>(pose_prior_fusion_correction_smooth_dt_node);
        const cv::FileNode pose_prior_fusion_correction_max_abs_node =
            fsSettings["tag_pose_prior_fusion_correction_max_abs_m"];
        if (!pose_prior_fusion_correction_max_abs_node.empty())
            TAG_POSE_PRIOR_FUSION_CORRECTION_MAX_ABS =
                static_cast<double>(pose_prior_fusion_correction_max_abs_node);
        const cv::FileNode pose_prior_fusion_correction_velocity_enable_node =
            fsSettings["tag_pose_prior_fusion_correction_velocity_enable"];
        if (!pose_prior_fusion_correction_velocity_enable_node.empty())
            TAG_POSE_PRIOR_FUSION_CORRECTION_VELOCITY_ENABLE =
                static_cast<int>(pose_prior_fusion_correction_velocity_enable_node);
        const cv::FileNode pose_prior_fusion_correction_velocity_dt_node =
            fsSettings["tag_pose_prior_fusion_correction_velocity_max_dt_s"];
        if (!pose_prior_fusion_correction_velocity_dt_node.empty())
            TAG_POSE_PRIOR_FUSION_CORRECTION_VELOCITY_MAX_DT =
                static_cast<double>(pose_prior_fusion_correction_velocity_dt_node);
        const cv::FileNode pose_prior_fusion_correction_velocity_position_sigma_node =
            fsSettings["tag_pose_prior_fusion_correction_velocity_position_sigma_m"];
        if (!pose_prior_fusion_correction_velocity_position_sigma_node.empty())
            TAG_POSE_PRIOR_FUSION_CORRECTION_VELOCITY_POSITION_SIGMA =
                static_cast<double>(
                    pose_prior_fusion_correction_velocity_position_sigma_node);
        const cv::FileNode pose_prior_fusion_correction_velocity_sigma_node =
            fsSettings["tag_pose_prior_fusion_correction_velocity_sigma_mps"];
        if (!pose_prior_fusion_correction_velocity_sigma_node.empty())
            TAG_POSE_PRIOR_FUSION_CORRECTION_VELOCITY_SIGMA =
                static_cast<double>(
                    pose_prior_fusion_correction_velocity_sigma_node);
        const cv::FileNode pose_prior_fusion_correction_velocity_zero_sigma_node =
            fsSettings["tag_pose_prior_fusion_correction_velocity_zero_sigma_mps"];
        if (!pose_prior_fusion_correction_velocity_zero_sigma_node.empty())
            TAG_POSE_PRIOR_FUSION_CORRECTION_VELOCITY_ZERO_SIGMA =
                static_cast<double>(
                    pose_prior_fusion_correction_velocity_zero_sigma_node);
        const cv::FileNode pose_prior_fusion_correction_velocity_max_abs_node =
            fsSettings["tag_pose_prior_fusion_correction_velocity_max_abs_mps"];
        if (!pose_prior_fusion_correction_velocity_max_abs_node.empty())
            TAG_POSE_PRIOR_FUSION_CORRECTION_VELOCITY_MAX_ABS =
                static_cast<double>(
                    pose_prior_fusion_correction_velocity_max_abs_node);
        const cv::FileNode pose_prior_motion_enable_node =
            fsSettings["tag_pose_prior_motion_enable"];
        if (!pose_prior_motion_enable_node.empty())
            TAG_POSE_PRIOR_MOTION_ENABLE =
                static_cast<int>(pose_prior_motion_enable_node);
        const cv::FileNode pose_prior_motion_max_dt_node =
            fsSettings["tag_pose_prior_motion_max_dt_s"];
        if (!pose_prior_motion_max_dt_node.empty())
            TAG_POSE_PRIOR_MOTION_MAX_DT =
                static_cast<double>(pose_prior_motion_max_dt_node);
        const cv::FileNode pose_prior_motion_position_sigma_node =
            fsSettings["tag_pose_prior_motion_position_sigma_m"];
        if (!pose_prior_motion_position_sigma_node.empty())
            TAG_POSE_PRIOR_MOTION_POSITION_SIGMA =
                static_cast<double>(pose_prior_motion_position_sigma_node);
        const cv::FileNode pose_prior_motion_velocity_sigma_node =
            fsSettings["tag_pose_prior_motion_velocity_sigma_mps"];
        if (!pose_prior_motion_velocity_sigma_node.empty())
            TAG_POSE_PRIOR_MOTION_VELOCITY_SIGMA =
                static_cast<double>(pose_prior_motion_velocity_sigma_node);
        const cv::FileNode pose_prior_velocity_enable_node =
            fsSettings["tag_pose_prior_velocity_enable"];
        if (!pose_prior_velocity_enable_node.empty())
            TAG_POSE_PRIOR_VELOCITY_ENABLE =
                static_cast<int>(pose_prior_velocity_enable_node);
        const cv::FileNode pose_prior_velocity_max_dt_node =
            fsSettings["tag_pose_prior_velocity_max_dt_s"];
        if (!pose_prior_velocity_max_dt_node.empty())
            TAG_POSE_PRIOR_VELOCITY_MAX_DT =
                static_cast<double>(pose_prior_velocity_max_dt_node);
        const cv::FileNode pose_prior_velocity_sigma_node =
            fsSettings["tag_pose_prior_velocity_sigma_mps"];
        if (!pose_prior_velocity_sigma_node.empty())
            TAG_POSE_PRIOR_VELOCITY_SIGMA =
                static_cast<double>(pose_prior_velocity_sigma_node);
        const cv::FileNode pose_prior_bridge_enable_node =
            fsSettings["tag_pose_prior_bridge_enable"];
        if (!pose_prior_bridge_enable_node.empty())
            TAG_POSE_PRIOR_BRIDGE_ENABLE =
                static_cast<int>(pose_prior_bridge_enable_node);
        const cv::FileNode pose_prior_bridge_max_gap_node =
            fsSettings["tag_pose_prior_bridge_max_gap_s"];
        if (!pose_prior_bridge_max_gap_node.empty())
            TAG_POSE_PRIOR_BRIDGE_MAX_GAP =
                static_cast<double>(pose_prior_bridge_max_gap_node);
        const cv::FileNode pose_prior_bridge_sigma_node =
            fsSettings["tag_pose_prior_bridge_position_sigma_m"];
        if (!pose_prior_bridge_sigma_node.empty())
            TAG_POSE_PRIOR_BRIDGE_POSITION_SIGMA =
                static_cast<double>(pose_prior_bridge_sigma_node);
        const cv::FileNode pose_prior_bridge_shape_weight_node =
            fsSettings["tag_pose_prior_bridge_shape_weight"];
        if (!pose_prior_bridge_shape_weight_node.empty())
            TAG_POSE_PRIOR_BRIDGE_SHAPE_WEIGHT =
                static_cast<double>(pose_prior_bridge_shape_weight_node);
        const cv::FileNode pose_prior_carry_enable_node =
            fsSettings["tag_pose_prior_carry_enable"];
        if (!pose_prior_carry_enable_node.empty())
            TAG_POSE_PRIOR_CARRY_ENABLE =
                static_cast<int>(pose_prior_carry_enable_node);
        const cv::FileNode pose_prior_carry_max_gap_node =
            fsSettings["tag_pose_prior_carry_max_gap_s"];
        if (!pose_prior_carry_max_gap_node.empty())
            TAG_POSE_PRIOR_CARRY_MAX_GAP =
                static_cast<double>(pose_prior_carry_max_gap_node);
        const cv::FileNode pose_prior_carry_sigma_node =
            fsSettings["tag_pose_prior_carry_position_sigma_m"];
        if (!pose_prior_carry_sigma_node.empty())
            TAG_POSE_PRIOR_CARRY_POSITION_SIGMA =
                static_cast<double>(pose_prior_carry_sigma_node);
        const cv::FileNode pose_prior_normalized_enable_node =
            fsSettings["tag_pose_prior_normalized_weight_enable"];
        if (!pose_prior_normalized_enable_node.empty())
            TAG_POSE_PRIOR_NORMALIZED_WEIGHT_ENABLE =
                static_cast<int>(pose_prior_normalized_enable_node);
        const cv::FileNode pose_prior_normalized_visual_node =
            fsSettings["tag_pose_prior_normalized_scale_visual_enable"];
        if (!pose_prior_normalized_visual_node.empty())
            TAG_POSE_PRIOR_NORMALIZED_SCALE_VISUAL_ENABLE =
                static_cast<int>(pose_prior_normalized_visual_node);
        const cv::FileNode pose_prior_normalized_imu_node =
            fsSettings["tag_pose_prior_normalized_scale_imu_enable"];
        if (!pose_prior_normalized_imu_node.empty())
            TAG_POSE_PRIOR_NORMALIZED_SCALE_IMU_ENABLE =
                static_cast<int>(pose_prior_normalized_imu_node);
        const cv::FileNode pose_prior_normalized_tag_gain_node =
            fsSettings["tag_pose_prior_normalized_tag_gain"];
        if (!pose_prior_normalized_tag_gain_node.empty())
            TAG_POSE_PRIOR_NORMALIZED_TAG_GAIN =
                static_cast<double>(pose_prior_normalized_tag_gain_node);
        const cv::FileNode pose_prior_normalized_vio_confidence_node =
            fsSettings["tag_pose_prior_normalized_vio_confidence"];
        if (!pose_prior_normalized_vio_confidence_node.empty())
            TAG_POSE_PRIOR_NORMALIZED_VIO_CONFIDENCE =
                static_cast<double>(
                    pose_prior_normalized_vio_confidence_node);
        const cv::FileNode pose_prior_normalized_reference_node =
            fsSettings["tag_pose_prior_normalized_reference_tag_weight"];
        if (!pose_prior_normalized_reference_node.empty())
            TAG_POSE_PRIOR_NORMALIZED_REFERENCE_TAG_WEIGHT =
                static_cast<double>(pose_prior_normalized_reference_node);
        const cv::FileNode pose_prior_normalized_min_tag_node =
            fsSettings["tag_pose_prior_normalized_min_tag_weight"];
        if (!pose_prior_normalized_min_tag_node.empty())
            TAG_POSE_PRIOR_NORMALIZED_MIN_TAG_WEIGHT =
                static_cast<double>(pose_prior_normalized_min_tag_node);
        const cv::FileNode pose_prior_normalized_min_vio_node =
            fsSettings["tag_pose_prior_normalized_min_vio_weight"];
        if (!pose_prior_normalized_min_vio_node.empty())
            TAG_POSE_PRIOR_NORMALIZED_MIN_VIO_WEIGHT =
                static_cast<double>(pose_prior_normalized_min_vio_node);
        const cv::FileNode pose_prior_visual_weight_scale_node =
            fsSettings["tag_pose_prior_visual_weight_scale"];
        if (!pose_prior_visual_weight_scale_node.empty())
            TAG_POSE_PRIOR_VISUAL_WEIGHT_SCALE =
                static_cast<double>(pose_prior_visual_weight_scale_node);
        const cv::FileNode pose_prior_imu_weight_scale_node =
            fsSettings["tag_pose_prior_imu_weight_scale"];
        if (!pose_prior_imu_weight_scale_node.empty())
            TAG_POSE_PRIOR_IMU_WEIGHT_SCALE =
                static_cast<double>(pose_prior_imu_weight_scale_node);
        const cv::FileNode pose_prior_marg_weight_scale_node =
            fsSettings["tag_pose_prior_marginalization_weight_scale"];
        if (!pose_prior_marg_weight_scale_node.empty())
            TAG_POSE_PRIOR_MARGINALIZATION_WEIGHT_SCALE =
                static_cast<double>(pose_prior_marg_weight_scale_node);
        const cv::FileNode pose_prior_output_frame_lag_node =
            fsSettings["tag_pose_prior_output_frame_lag"];
        if (!pose_prior_output_frame_lag_node.empty())
            TAG_POSE_PRIOR_OUTPUT_FRAME_LAG =
                static_cast<int>(pose_prior_output_frame_lag_node);
        const cv::FileNode pose_prior_output_delay_node =
            fsSettings["tag_pose_prior_output_delay_s"];
        if (!pose_prior_output_delay_node.empty())
            TAG_POSE_PRIOR_OUTPUT_DELAY =
                static_cast<double>(pose_prior_output_delay_node);
        const cv::FileNode pose_prior_output_time_offset_node =
            fsSettings["tag_pose_prior_output_time_offset_s"];
        if (!pose_prior_output_time_offset_node.empty())
            TAG_POSE_PRIOR_OUTPUT_TIME_OFFSET =
                static_cast<double>(pose_prior_output_time_offset_node);
        const cv::FileNode pose_prior_output_deduplicate_node =
            fsSettings["tag_pose_prior_output_deduplicate_enable"];
        if (!pose_prior_output_deduplicate_node.empty())
            TAG_POSE_PRIOR_OUTPUT_DEDUPLICATE_ENABLE =
                static_cast<int>(pose_prior_output_deduplicate_node);
        const cv::FileNode pose_prior_direct_output_node =
            fsSettings["tag_pose_prior_direct_output_enable"];
        if (!pose_prior_direct_output_node.empty())
            TAG_POSE_PRIOR_DIRECT_OUTPUT =
                static_cast<int>(pose_prior_direct_output_node);
        const cv::FileNode pose_prior_direct_relay_node =
            fsSettings["tag_pose_prior_direct_relay_enable"];
        if (!pose_prior_direct_relay_node.empty())
            TAG_POSE_PRIOR_DIRECT_RELAY_OUTPUT =
                static_cast<int>(pose_prior_direct_relay_node);
        const cv::FileNode pose_prior_direct_time_offset_node =
            fsSettings["tag_pose_prior_direct_output_time_offset_s"];
        if (!pose_prior_direct_time_offset_node.empty())
            TAG_POSE_PRIOR_DIRECT_OUTPUT_TIME_OFFSET =
                static_cast<double>(pose_prior_direct_time_offset_node);
        const cv::FileNode pose_prior_external_fuser_node =
            fsSettings["tag_pose_prior_external_fuser_output_enable"];
        if (!pose_prior_external_fuser_node.empty())
            TAG_POSE_PRIOR_EXTERNAL_FUSER_OUTPUT =
                static_cast<int>(pose_prior_external_fuser_node);
        const cv::FileNode pose_prior_output_correction_node =
            fsSettings["tag_pose_prior_output_correction_enable"];
        if (!pose_prior_output_correction_node.empty())
            TAG_POSE_PRIOR_OUTPUT_CORRECTION_ENABLE =
                static_cast<int>(pose_prior_output_correction_node);
        const cv::FileNode pose_prior_output_correction_alpha_node =
            fsSettings["tag_pose_prior_output_correction_alpha"];
        if (!pose_prior_output_correction_alpha_node.empty())
            TAG_POSE_PRIOR_OUTPUT_CORRECTION_ALPHA =
                static_cast<double>(pose_prior_output_correction_alpha_node);
        const cv::FileNode pose_prior_output_correction_max_map_jump_node =
            fsSettings["tag_pose_prior_output_correction_max_map_jump_m"];
        if (!pose_prior_output_correction_max_map_jump_node.empty())
            TAG_POSE_PRIOR_OUTPUT_CORRECTION_MAX_MAP_JUMP =
                static_cast<double>(pose_prior_output_correction_max_map_jump_node);
        const cv::FileNode pose_prior_output_correction_reference_alpha_node =
            fsSettings["tag_pose_prior_output_correction_reference_alpha"];
        if (!pose_prior_output_correction_reference_alpha_node.empty())
            TAG_POSE_PRIOR_OUTPUT_CORRECTION_REFERENCE_ALPHA =
                static_cast<double>(pose_prior_output_correction_reference_alpha_node);
        const cv::FileNode pose_prior_vins_informed_output_node =
            fsSettings["tag_pose_prior_vins_informed_output_enable"];
        if (!pose_prior_vins_informed_output_node.empty())
            TAG_POSE_PRIOR_VINS_INFORMED_OUTPUT_ENABLE =
                static_cast<int>(pose_prior_vins_informed_output_node);
        const cv::FileNode pose_prior_vins_informed_window_node =
            fsSettings["tag_pose_prior_vins_informed_window_s"];
        if (!pose_prior_vins_informed_window_node.empty())
            TAG_POSE_PRIOR_VINS_INFORMED_WINDOW =
                static_cast<double>(pose_prior_vins_informed_window_node);
        const cv::FileNode pose_prior_vins_informed_threshold_node =
            fsSettings["tag_pose_prior_vins_informed_position_threshold_m"];
        if (!pose_prior_vins_informed_threshold_node.empty())
            TAG_POSE_PRIOR_VINS_INFORMED_POSITION_THRESHOLD =
                static_cast<double>(pose_prior_vins_informed_threshold_node);
        const cv::FileNode pose_prior_vins_informed_min_samples_node =
            fsSettings["tag_pose_prior_vins_informed_min_samples"];
        if (!pose_prior_vins_informed_min_samples_node.empty())
            TAG_POSE_PRIOR_VINS_INFORMED_MIN_SAMPLES =
                static_cast<int>(pose_prior_vins_informed_min_samples_node);
        const cv::FileNode pose_prior_vins_informed_fit_window_node =
            fsSettings["tag_pose_prior_vins_informed_fit_window_s"];
        if (!pose_prior_vins_informed_fit_window_node.empty())
            TAG_POSE_PRIOR_VINS_INFORMED_FIT_WINDOW =
                static_cast<double>(pose_prior_vins_informed_fit_window_node);
        const cv::FileNode pose_prior_vins_informed_min_pairs_node =
            fsSettings["tag_pose_prior_vins_informed_min_pairs"];
        if (!pose_prior_vins_informed_min_pairs_node.empty())
            TAG_POSE_PRIOR_VINS_INFORMED_MIN_PAIRS =
                static_cast<int>(pose_prior_vins_informed_min_pairs_node);
        const cv::FileNode pose_prior_vins_informed_consistency_node =
            fsSettings["tag_pose_prior_vins_informed_consistency_threshold_m"];
        if (!pose_prior_vins_informed_consistency_node.empty())
            TAG_POSE_PRIOR_VINS_INFORMED_CONSISTENCY_THRESHOLD =
                static_cast<double>(pose_prior_vins_informed_consistency_node);
        const cv::FileNode pose_prior_vins_informed_min_keep_node =
            fsSettings["tag_pose_prior_vins_informed_min_keep_ratio"];
        if (!pose_prior_vins_informed_min_keep_node.empty())
            TAG_POSE_PRIOR_VINS_INFORMED_MIN_KEEP_RATIO =
                static_cast<double>(pose_prior_vins_informed_min_keep_node);
        const cv::FileNode pose_prior_vins_informed_max_fit_rmse_node =
            fsSettings["tag_pose_prior_vins_informed_max_fit_rmse_for_gate_m"];
        if (!pose_prior_vins_informed_max_fit_rmse_node.empty())
            TAG_POSE_PRIOR_VINS_INFORMED_MAX_FIT_RMSE_FOR_GATE =
                static_cast<double>(pose_prior_vins_informed_max_fit_rmse_node);
        const cv::FileNode pose_prior_vins_informed_interp_node =
            fsSettings["tag_pose_prior_vins_informed_interp_max_support_s"];
        if (!pose_prior_vins_informed_interp_node.empty())
            TAG_POSE_PRIOR_VINS_INFORMED_INTERP_MAX_SUPPORT =
                static_cast<double>(pose_prior_vins_informed_interp_node);

        if (TAG_DETECTION_TOPIC.empty()) TAG_DETECTION_TOPIC = "/tag_detections";
        if (TAG_MAP_FRAME.empty()) TAG_MAP_FRAME = "map";
        if (TAG_VIO_FRAME.empty()) TAG_VIO_FRAME = "world";
        if (TAG_POSE_PRIOR_TOPIC.empty()) TAG_POSE_PRIOR_TOPIC = "/tag_pose_prior";
        if (TAG_POSE_PRIOR_HEALTH_LOG_PATH.empty())
            TAG_POSE_PRIOR_HEALTH_LOG_PATH =
                OUTPUT_FOLDER + "/tag_pose_prior_factor_health.csv";
        else if (TAG_POSE_PRIOR_HEALTH_LOG_PATH.front() != '/')
            TAG_POSE_PRIOR_HEALTH_LOG_PATH =
                configPath + "/" + TAG_POSE_PRIOR_HEALTH_LOG_PATH;

        const bool invalid_tag_options =
            TAG_MAP_FILE.empty() || TAG_SYNC_TOLERANCE < 0.0 || TAG_WAIT_TIMEOUT < 0.0 ||
            TAG_DEFAULT_CORNER_SIGMA_PX <= 0.0 || TAG_HUBER_DELTA <= 0.0 ||
            TAG_CENTER_SIGMA <= 0.0 ||
            (TAG_FACTOR_MODE != "corners" && TAG_FACTOR_MODE != "center") ||
            TAG_OUTLIER_ANGLE <= 0.0 || TAG_MIN_DECISION_MARGIN < 0.0 ||
            TAG_MAX_HAMMING < 0 || TAG_MIN_EDGE_PX <= 0.0 ||
            TAG_MIN_RAY_Z < 0.0 || TAG_MIN_RAY_Z >= 1.0 ||
            TAG_AUTOSAVE_EVERY_N_SOLVES < 0 ||
            (TAG_FIX_MAP_ALIGNMENT_AFTER_INIT != 0 && TAG_FIX_MAP_ALIGNMENT_AFTER_INIT != 1) ||
            TAG_ALIGNMENT_MIN_RESIDUALS < 1 || TAG_ALIGNMENT_MIN_TAGS < 1 ||
            TAG_ALIGNMENT_INIT_GATE < 0.0 || TAG_ALIGNMENT_MEDIAN_GATE <= 0.0 ||
            TAG_ALIGNMENT_P90_GATE <= 0.0 || TAG_MAP_FRAME == TAG_VIO_FRAME ||
            (TAG_POSE_PRIOR_ENABLE != 0 &&
             (TAG_POSE_PRIOR_SYNC_TOLERANCE < 0.0 ||
              !std::isfinite(TAG_POSE_PRIOR_INPUT_TIME_OFFSET) ||
              (TAG_POSE_PRIOR_INTERPOLATE_ENABLE != 0 &&
               TAG_POSE_PRIOR_INTERPOLATE_ENABLE != 1) ||
              TAG_POSE_PRIOR_POSITION_SIGMA <= 0.0 ||
              TAG_POSE_PRIOR_ROTATION_SIGMA <= 0.0 ||
              (TAG_POSE_PRIOR_USE_MESSAGE_COVARIANCE != 0 &&
               TAG_POSE_PRIOR_USE_MESSAGE_COVARIANCE != 1) ||
              TAG_POSE_PRIOR_HUBER_DELTA <= 0.0 ||
              (TAG_POSE_PRIOR_FACTOR_MODE != "map_body" &&
               TAG_POSE_PRIOR_FACTOR_MODE != "vio_body") ||
              TAG_POSE_PRIOR_MAX_TRANSLATION_ERROR <= 0.0 ||
              TAG_POSE_PRIOR_MAX_ROTATION_ERROR <= 0.0 ||
              (TAG_POSE_PRIOR_CONFIDENCE_ENABLE != 0 &&
               TAG_POSE_PRIOR_CONFIDENCE_ENABLE != 1) ||
              (TAG_POSE_PRIOR_SELF_CONFIDENCE_ENABLE != 0 &&
               TAG_POSE_PRIOR_SELF_CONFIDENCE_ENABLE != 1) ||
              (TAG_POSE_PRIOR_COVARIANCE_CONFIDENCE_ENABLE != 0 &&
               TAG_POSE_PRIOR_COVARIANCE_CONFIDENCE_ENABLE != 1) ||
              (TAG_POSE_PRIOR_TEMPORAL_CONFIDENCE_ENABLE != 0 &&
               TAG_POSE_PRIOR_TEMPORAL_CONFIDENCE_ENABLE != 1) ||
              TAG_POSE_PRIOR_TEMPORAL_WINDOW <= 0.0 ||
              TAG_POSE_PRIOR_TEMPORAL_THRESHOLD <= 0.0 ||
              TAG_POSE_PRIOR_TEMPORAL_MIN_SAMPLES < 1 ||
              (TAG_POSE_PRIOR_TEMPORAL_HARD_REJECT_ENABLE != 0 &&
               TAG_POSE_PRIOR_TEMPORAL_HARD_REJECT_ENABLE != 1) ||
              TAG_POSE_PRIOR_TEMPORAL_HARD_REJECT_THRESHOLD <= 0.0 ||
              (TAG_POSE_PRIOR_VIO_CONSISTENCY_ENABLE != 0 &&
               TAG_POSE_PRIOR_VIO_CONSISTENCY_ENABLE != 1) ||
              TAG_POSE_PRIOR_VIO_CONSISTENCY_MIN_WINDOW_FRAMES < 0 ||
              (TAG_POSE_PRIOR_SOFT_GATE_ENABLE != 0 &&
               TAG_POSE_PRIOR_SOFT_GATE_ENABLE != 1) ||
              (TAG_POSE_PRIOR_TEMPORAL_MODEL != "median" &&
               TAG_POSE_PRIOR_TEMPORAL_MODEL != "linear") ||
              TAG_POSE_PRIOR_SOFT_TRANSLATION_THRESHOLD <= 0.0 ||
              TAG_POSE_PRIOR_SOFT_ROTATION_THRESHOLD <= 0.0 ||
              TAG_POSE_PRIOR_MAX_SIGMA_SCALE < 1.0 ||
              TAG_POSE_PRIOR_CONFIDENCE_HARD_REJECT_TRANSLATION < 0.0 ||
              TAG_POSE_PRIOR_CONFIDENCE_HARD_REJECT_ROTATION < 0.0 ||
              (TAG_POSE_PRIOR_HEALTH_LOG_ENABLE != 0 &&
               TAG_POSE_PRIOR_HEALTH_LOG_ENABLE != 1) ||
              (TAG_POSE_PRIOR_SEED_ENABLE != 0 &&
               TAG_POSE_PRIOR_SEED_ENABLE != 1) ||
              TAG_POSE_PRIOR_SEED_ALPHA < 0.0 ||
              TAG_POSE_PRIOR_SEED_ALPHA > 1.0 ||
              TAG_POSE_PRIOR_SEED_ROTATION_ALPHA < 0.0 ||
              TAG_POSE_PRIOR_SEED_ROTATION_ALPHA > 1.0 ||
              (TAG_POSE_PRIOR_MAP_ALIGNMENT_REFINE_ENABLE != 0 &&
               TAG_POSE_PRIOR_MAP_ALIGNMENT_REFINE_ENABLE != 1) ||
              TAG_POSE_PRIOR_MAP_ALIGNMENT_REFINE_MIN_PAIRS < 2 ||
              TAG_POSE_PRIOR_MAP_ALIGNMENT_REFINE_MAX_PAIR_ERROR <= 0.0 ||
              TAG_POSE_PRIOR_MAP_ALIGNMENT_REFINE_ALPHA <= 0.0 ||
              TAG_POSE_PRIOR_MAP_ALIGNMENT_REFINE_ALPHA > 1.0 ||
              TAG_POSE_PRIOR_MAP_ALIGNMENT_REFINE_MAX_TRANSLATION_STEP < 0.0 ||
              TAG_POSE_PRIOR_MAP_ALIGNMENT_REFINE_MAX_ROTATION_STEP < 0.0 ||
              (TAG_POSE_PRIOR_STATE_CORRECTION_ENABLE != 0 &&
               TAG_POSE_PRIOR_STATE_CORRECTION_ENABLE != 1) ||
              (TAG_POSE_PRIOR_STATE_CORRECTION_SCOPE != "latest" &&
               TAG_POSE_PRIOR_STATE_CORRECTION_SCOPE != "window") ||
              TAG_POSE_PRIOR_STATE_CORRECTION_ALPHA <= 0.0 ||
              TAG_POSE_PRIOR_STATE_CORRECTION_ALPHA > 1.0 ||
              TAG_POSE_PRIOR_STATE_CORRECTION_ROTATION_ALPHA < 0.0 ||
              TAG_POSE_PRIOR_STATE_CORRECTION_ROTATION_ALPHA > 1.0 ||
              TAG_POSE_PRIOR_STATE_CORRECTION_MAX_TRANSLATION_STEP < 0.0 ||
              TAG_POSE_PRIOR_STATE_CORRECTION_MAX_ROTATION_STEP < 0.0 ||
              (TAG_POSE_PRIOR_RELATIVE_ENABLE != 0 &&
               TAG_POSE_PRIOR_RELATIVE_ENABLE != 1) ||
              TAG_POSE_PRIOR_RELATIVE_MAX_DT <= 0.0 ||
              TAG_POSE_PRIOR_RELATIVE_POSITION_SIGMA <= 0.0 ||
              (TAG_POSE_PRIOR_FUSION_CORRECTION_ENABLE != 0 &&
               TAG_POSE_PRIOR_FUSION_CORRECTION_ENABLE != 1) ||
              (TAG_POSE_PRIOR_FUSION_CORRECTION_REPLACE_ABSOLUTE_ENABLE != 0 &&
               TAG_POSE_PRIOR_FUSION_CORRECTION_REPLACE_ABSOLUTE_ENABLE != 1) ||
              (TAG_POSE_PRIOR_FUSION_CORRECTION_OUTPUT_ENABLE != 0 &&
               TAG_POSE_PRIOR_FUSION_CORRECTION_OUTPUT_ENABLE != 1) ||
              (TAG_POSE_PRIOR_FUSION_CORRECTION_NEAREST_ENABLE != 0 &&
               TAG_POSE_PRIOR_FUSION_CORRECTION_NEAREST_ENABLE != 1) ||
              TAG_POSE_PRIOR_FUSION_CORRECTION_NEAREST_MAX_DT <= 0.0 ||
              (TAG_POSE_PRIOR_FUSION_POSITION_ENABLE != 0 &&
               TAG_POSE_PRIOR_FUSION_POSITION_ENABLE != 1) ||
              (TAG_POSE_PRIOR_FUSION_POSITION_OUTPUT_ENABLE != 0 &&
               TAG_POSE_PRIOR_FUSION_POSITION_OUTPUT_ENABLE != 1) ||
              TAG_POSE_PRIOR_FUSION_POSITION_TAG_SIGMA <= 0.0 ||
              TAG_POSE_PRIOR_FUSION_POSITION_VIO_SIGMA <= 0.0 ||
              TAG_POSE_PRIOR_FUSION_POSITION_RELATIVE_SIGMA <= 0.0 ||
              TAG_POSE_PRIOR_FUSION_POSITION_RELATIVE_MAX_DT <= 0.0 ||
              TAG_POSE_PRIOR_FUSION_CORRECTION_TAG_SIGMA <= 0.0 ||
              TAG_POSE_PRIOR_FUSION_CORRECTION_ZERO_SIGMA <= 0.0 ||
              TAG_POSE_PRIOR_FUSION_CORRECTION_SMOOTH_SIGMA <= 0.0 ||
              TAG_POSE_PRIOR_FUSION_CORRECTION_SMOOTH_MAX_DT <= 0.0 ||
              TAG_POSE_PRIOR_FUSION_CORRECTION_MAX_ABS < 0.0 ||
              (TAG_POSE_PRIOR_FUSION_CORRECTION_VELOCITY_ENABLE != 0 &&
               TAG_POSE_PRIOR_FUSION_CORRECTION_VELOCITY_ENABLE != 1) ||
              TAG_POSE_PRIOR_FUSION_CORRECTION_VELOCITY_MAX_DT <= 0.0 ||
              TAG_POSE_PRIOR_FUSION_CORRECTION_VELOCITY_POSITION_SIGMA <= 0.0 ||
              TAG_POSE_PRIOR_FUSION_CORRECTION_VELOCITY_SIGMA <= 0.0 ||
              TAG_POSE_PRIOR_FUSION_CORRECTION_VELOCITY_ZERO_SIGMA <= 0.0 ||
              TAG_POSE_PRIOR_FUSION_CORRECTION_VELOCITY_MAX_ABS < 0.0 ||
              (TAG_POSE_PRIOR_MOTION_ENABLE != 0 &&
               TAG_POSE_PRIOR_MOTION_ENABLE != 1) ||
              TAG_POSE_PRIOR_MOTION_MAX_DT <= 0.0 ||
              TAG_POSE_PRIOR_MOTION_POSITION_SIGMA <= 0.0 ||
              TAG_POSE_PRIOR_MOTION_VELOCITY_SIGMA <= 0.0 ||
              (TAG_POSE_PRIOR_VELOCITY_ENABLE != 0 &&
               TAG_POSE_PRIOR_VELOCITY_ENABLE != 1) ||
              TAG_POSE_PRIOR_VELOCITY_MAX_DT <= 0.0 ||
              TAG_POSE_PRIOR_VELOCITY_SIGMA <= 0.0 ||
              (TAG_POSE_PRIOR_BRIDGE_ENABLE != 0 &&
               TAG_POSE_PRIOR_BRIDGE_ENABLE != 1) ||
              TAG_POSE_PRIOR_BRIDGE_MAX_GAP <= 0.0 ||
              TAG_POSE_PRIOR_BRIDGE_POSITION_SIGMA <= 0.0 ||
              TAG_POSE_PRIOR_BRIDGE_SHAPE_WEIGHT < 0.0 ||
              TAG_POSE_PRIOR_BRIDGE_SHAPE_WEIGHT > 1.0 ||
              (TAG_POSE_PRIOR_CARRY_ENABLE != 0 &&
               TAG_POSE_PRIOR_CARRY_ENABLE != 1) ||
              TAG_POSE_PRIOR_CARRY_MAX_GAP <= 0.0 ||
              TAG_POSE_PRIOR_CARRY_POSITION_SIGMA <= 0.0 ||
              (TAG_POSE_PRIOR_NORMALIZED_WEIGHT_ENABLE != 0 &&
               TAG_POSE_PRIOR_NORMALIZED_WEIGHT_ENABLE != 1) ||
              (TAG_POSE_PRIOR_NORMALIZED_SCALE_VISUAL_ENABLE != 0 &&
               TAG_POSE_PRIOR_NORMALIZED_SCALE_VISUAL_ENABLE != 1) ||
              (TAG_POSE_PRIOR_NORMALIZED_SCALE_IMU_ENABLE != 0 &&
               TAG_POSE_PRIOR_NORMALIZED_SCALE_IMU_ENABLE != 1) ||
              TAG_POSE_PRIOR_NORMALIZED_TAG_GAIN < 0.0 ||
              TAG_POSE_PRIOR_NORMALIZED_VIO_CONFIDENCE < 0.0 ||
              TAG_POSE_PRIOR_NORMALIZED_REFERENCE_TAG_WEIGHT <= 0.0 ||
              TAG_POSE_PRIOR_NORMALIZED_REFERENCE_TAG_WEIGHT >= 1.0 ||
              TAG_POSE_PRIOR_NORMALIZED_MIN_TAG_WEIGHT < 0.0 ||
              TAG_POSE_PRIOR_NORMALIZED_MIN_TAG_WEIGHT >= 1.0 ||
              TAG_POSE_PRIOR_NORMALIZED_MIN_VIO_WEIGHT < 0.0 ||
              TAG_POSE_PRIOR_NORMALIZED_MIN_VIO_WEIGHT >= 1.0 ||
              TAG_POSE_PRIOR_NORMALIZED_MIN_TAG_WEIGHT +
                      TAG_POSE_PRIOR_NORMALIZED_MIN_VIO_WEIGHT >=
                  1.0 ||
              TAG_POSE_PRIOR_VISUAL_WEIGHT_SCALE <= 0.0 ||
              TAG_POSE_PRIOR_IMU_WEIGHT_SCALE <= 0.0 ||
              TAG_POSE_PRIOR_MARGINALIZATION_WEIGHT_SCALE <= 0.0 ||
              TAG_POSE_PRIOR_OUTPUT_FRAME_LAG < 0 ||
              TAG_POSE_PRIOR_OUTPUT_FRAME_LAG > WINDOW_SIZE ||
              TAG_POSE_PRIOR_OUTPUT_DELAY < 0.0 ||
              !std::isfinite(TAG_POSE_PRIOR_OUTPUT_TIME_OFFSET) ||
              (TAG_POSE_PRIOR_OUTPUT_DEDUPLICATE_ENABLE != 0 &&
               TAG_POSE_PRIOR_OUTPUT_DEDUPLICATE_ENABLE != 1) ||
              (TAG_POSE_PRIOR_OUTPUT_CORRECTION_ENABLE != 0 &&
               TAG_POSE_PRIOR_OUTPUT_CORRECTION_ENABLE != 1) ||
              TAG_POSE_PRIOR_OUTPUT_CORRECTION_ALPHA <= 0.0 ||
              TAG_POSE_PRIOR_OUTPUT_CORRECTION_ALPHA > 1.0 ||
              TAG_POSE_PRIOR_OUTPUT_CORRECTION_MAX_MAP_JUMP < 0.0 ||
              TAG_POSE_PRIOR_OUTPUT_CORRECTION_REFERENCE_ALPHA <= 0.0 ||
              TAG_POSE_PRIOR_OUTPUT_CORRECTION_REFERENCE_ALPHA > 1.0 ||
              (TAG_POSE_PRIOR_VINS_INFORMED_OUTPUT_ENABLE != 0 &&
               TAG_POSE_PRIOR_VINS_INFORMED_OUTPUT_ENABLE != 1) ||
              TAG_POSE_PRIOR_VINS_INFORMED_WINDOW <= 0.0 ||
              TAG_POSE_PRIOR_VINS_INFORMED_POSITION_THRESHOLD <= 0.0 ||
              TAG_POSE_PRIOR_VINS_INFORMED_MIN_SAMPLES < 1 ||
              TAG_POSE_PRIOR_VINS_INFORMED_FIT_WINDOW <= 0.0 ||
              TAG_POSE_PRIOR_VINS_INFORMED_MIN_PAIRS < 1 ||
              TAG_POSE_PRIOR_VINS_INFORMED_CONSISTENCY_THRESHOLD <= 0.0 ||
              TAG_POSE_PRIOR_VINS_INFORMED_MIN_KEEP_RATIO < 0.0 ||
              TAG_POSE_PRIOR_VINS_INFORMED_MIN_KEEP_RATIO > 1.0 ||
              TAG_POSE_PRIOR_VINS_INFORMED_MAX_FIT_RMSE_FOR_GATE < 0.0 ||
              TAG_POSE_PRIOR_VINS_INFORMED_INTERP_MAX_SUPPORT <= 0.0 ||
              (TAG_POSE_PRIOR_DIRECT_OUTPUT != 0 &&
               TAG_POSE_PRIOR_DIRECT_OUTPUT != 1) ||
              (TAG_POSE_PRIOR_DIRECT_RELAY_OUTPUT != 0 &&
               TAG_POSE_PRIOR_DIRECT_RELAY_OUTPUT != 1) ||
              (TAG_POSE_PRIOR_EXTERNAL_FUSER_OUTPUT != 0 &&
               TAG_POSE_PRIOR_EXTERNAL_FUSER_OUTPUT != 1)));
        if (invalid_tag_options)
        {
            ROS_ERROR("Invalid tag fusion configuration; disabling tag fusion");
            ENABLE_TAGS = 0;
        }
    }

    printf("USE_IMU: %d\n", USE_IMU);
    if(USE_IMU)
    {
        fsSettings["imu_topic"] >> IMU_TOPIC;
        printf("IMU_TOPIC: %s\n", IMU_TOPIC.c_str());
        ACC_N = fsSettings["acc_n"];
        ACC_W = fsSettings["acc_w"];
        GYR_N = fsSettings["gyr_n"];
        GYR_W = fsSettings["gyr_w"];
        G.z() = fsSettings["g_norm"];
    }

    SOLVER_TIME = fsSettings["max_solver_time"];
    NUM_ITERATIONS = fsSettings["max_num_iterations"];
    MIN_PARALLAX = fsSettings["keyframe_parallax"];
    MIN_PARALLAX = MIN_PARALLAX / FOCAL_LENGTH;

    fsSettings["output_path"] >> OUTPUT_FOLDER;
    VINS_RESULT_PATH = OUTPUT_FOLDER + "/vio.csv";
    std::cout << "result path " << VINS_RESULT_PATH << std::endl;
    std::ofstream fout(VINS_RESULT_PATH, std::ios::out);
    fout.close();

    RIC.resize(2);
    TIC.resize(2);

    ESTIMATE_EXTRINSIC = fsSettings["estimate_extrinsic"];
    if (ESTIMATE_EXTRINSIC == 2)
    {
        ROS_WARN("have no prior about extrinsic param, calibrate extrinsic param");
        RIC[0] = Eigen::Matrix3d::Identity();
        TIC[0] = Eigen::Vector3d::Zero();
        EX_CALIB_RESULT_PATH = OUTPUT_FOLDER + "/extrinsic_parameter.csv";
    }
    else 
    {
        if ( ESTIMATE_EXTRINSIC == 1)
        {
            ROS_WARN(" Optimize extrinsic param around initial guess!");
            EX_CALIB_RESULT_PATH = OUTPUT_FOLDER + "/extrinsic_parameter.csv";
        }
        if (ESTIMATE_EXTRINSIC == 0)
            ROS_WARN(" fix extrinsic param ");

        cv::Mat cv_T;
        fsSettings["body_T_cam0"] >> cv_T;
        Eigen::Matrix4d T;
        cv::cv2eigen(cv_T, T);
        RIC[0] = T.block<3, 3>(0, 0);
        TIC[0] = T.block<3, 1>(0, 3);
    } 
    
    NUM_OF_CAM = fsSettings["num_of_cam"];
    printf("camera number %d\n", NUM_OF_CAM);

    if(NUM_OF_CAM != 1 && NUM_OF_CAM != 2)
    {
        printf("num_of_cam should be 1 or 2\n");
        assert(0);
    }


    int pn = config_file.find_last_of('/');
    configPath = config_file.substr(0, pn);

    if (LINE_PLANE_FEATURE_ENABLE)
    {
        ROS_INFO("Line/plane structural features: balance=%d top_extra=%d side_extra=%d "
                 "min_len=%.1fpx step=%.1fpx min_dist=%d top_rows=%d side_rows=%d "
                 "min_lack_ratio=%.2f endpoint_radius=%d intersection=%d min_angle=%.1fdeg "
                 "after_init_only=%d",
                 LINE_PLANE_BALANCE_ENABLE, LINE_PLANE_TOP_EXTRA_CNT, LINE_PLANE_SIDE_EXTRA_CNT,
                 LINE_PLANE_MIN_LENGTH_PX, LINE_PLANE_SAMPLE_STEP_PX,
                 LINE_PLANE_MIN_DIST, LINE_PLANE_TOP_GRID_ROWS,
                 LINE_PLANE_SIDE_GRID_ROWS, LINE_PLANE_MIN_LACK_RATIO,
                 LINE_PLANE_ENDPOINT_RADIUS_PX, LINE_PLANE_INTERSECTION_ENABLE,
                 LINE_PLANE_MIN_INTERSECTION_ANGLE_DEG, LINE_PLANE_AFTER_INIT_ONLY);
    }
    if (NOTAG_PLANAR_PRIOR_ENABLE)
    {
        ROS_INFO("No-tag planar motion prior: z_sigma=%.4fm up_sigma=%.4f",
                 NOTAG_PLANAR_Z_SIGMA, NOTAG_PLANAR_UP_SIGMA);
    }

    if (ENABLE_TAGS)
    {
        if (!TAG_MAP_FILE.empty() && TAG_MAP_FILE.front() != '/')
            TAG_MAP_FILE = configPath + "/" + TAG_MAP_FILE;
        if (TAG_MAP_OUTPUT.empty())
            TAG_MAP_OUTPUT = OUTPUT_FOLDER + "/refined_tag_map.yaml";
        else if (TAG_MAP_OUTPUT.front() != '/')
            TAG_MAP_OUTPUT = configPath + "/" + TAG_MAP_OUTPUT;
        ROS_INFO("Tag fusion enabled: map=%s, mode=%s, observations=%s",
                 TAG_MAP_FILE.c_str(), TAG_REFINE_MAP ? "refine" : "fixed",
                 TAG_DETECTION_TOPIC.c_str());
        ROS_INFO("Tag factor mode: %s center_sigma=%.3fdeg fix_map_alignment_after_init=%d",
                 TAG_FACTOR_MODE.c_str(), TAG_CENTER_SIGMA * 180.0 / M_PI,
                 TAG_FIX_MAP_ALIGNMENT_AFTER_INIT);
        ROS_INFO("Tag alignment: robust=%d min_residuals=%d min_tags=%d init_gate=%.3fdeg "
                 "median_gate=%.3fdeg p90_gate=%.3fdeg outlier_gate=%.3fdeg min_ray_z=%.3f",
                 TAG_ALIGNMENT_ROBUST_INIT, TAG_ALIGNMENT_MIN_RESIDUALS,
                 TAG_ALIGNMENT_MIN_TAGS,
                 (TAG_ALIGNMENT_INIT_GATE > 0.0 ? TAG_ALIGNMENT_INIT_GATE
                                                : std::max(TAG_OUTLIER_ANGLE * 3.0, 0.10)) *
                     180.0 / M_PI,
                 TAG_ALIGNMENT_MEDIAN_GATE * 180.0 / M_PI,
                 TAG_ALIGNMENT_P90_GATE * 180.0 / M_PI,
                 TAG_OUTLIER_ANGLE * 180.0 / M_PI,
                 TAG_MIN_RAY_Z);
        if (TAG_POSE_PRIOR_ENABLE)
        {
            ROS_INFO("Tag pose prior: topic=%s mode=%s sync=%.3fs input_offset=%.6fs "
                     "sigma=%.4fm/%.3fdeg use_msg_cov=%d "
                     "gate=%.3fm/%.3fdeg huber=%.3f confidence=%d "
                     "self=%d covariance=%d temporal=%d window=%.3fs threshold=%.3fm "
                     "min=%d temporal_hard=%d temporal_hard_threshold=%.3fm "
                     "vio_consistency=%d vio_min_window=%d soft_gate=%d "
                     "soft_threshold=%.3fm/%.3fdeg max_sigma_scale=%.1f "
                     "hard_reject=%.3fm/%.3fdeg health_log=%d health_path=%s "
                     "map_refine=%d map_refine_min=%d map_refine_gate=%.3fm "
                     "map_refine_alpha=%.3f map_refine_step=%.3fm/%.3fdeg "
                     "state_correction=%d state_scope=%s state_alpha=%.3f "
                     "state_rot_alpha=%.3f state_step=%.3fm/%.3fdeg "
                     "fusion_correction=%d replace_abs=%d correction_output=%d "
                     "correction_nearest=%d nearest_dt=%.3fs correction_raw_prior=%d "
                     "fusion_position=%d fusion_position_output=%d "
                     "fusion_position_vio_anchor=%d "
                     "fusion_position_sigma=%.6fm/%.6fm/%.3fm/%.6fm "
                     "fusion_position_rel_dt=%.3fs rel_step=%.3fm "
                     "correction_sigma=%.6fm zero_sigma=%.3fm "
                     "smooth_sigma=%.6fm smooth_dt=%.3fs correction_bound=%.3fm "
                     "correction_velocity=%d correction_velocity_dt=%.3fs "
                     "correction_velocity_sigma=%.6fm/%.6fmps "
                     "correction_velocity_zero=%.6fmps correction_velocity_bound=%.3fmps "
                     "motion=%d motion_dt=%.3fs motion_sigma=%.6fm/%.6fmps "
                     "bridge=%d bridge_gap=%.3fs bridge_sigma=%.6fm "
                     "bridge_shape=%.3f "
                     "carry=%d carry_gap=%.3fs carry_sigma=%.6fm "
                     "normalized=%d norm_visual=%d norm_imu=%d "
                     "norm_tag_gain=%.3f norm_vio_conf=%.3f "
                     "norm_ref=%.3f norm_floor=%.3f/%.3f "
                     "output_lag=%d output_delay=%.6fs output_offset=%.6fs output_dedup=%d "
                     "output_correction=%d "
                     "correction_alpha=%.3f correction_jump=%.3fm "
                     "vins_informed_output=%d vi_window=%.3fs vi_threshold=%.3fm "
                     "vi_min_samples=%d vi_fit_window=%.3fs vi_min_pairs=%d "
                     "vi_consistency=%.3fm vi_keep_ratio=%.3f "
                     "vi_max_fit_rmse=%.3fm vi_interp=%.3fs "
                     "reference_alpha=%.3f external_fuser_output=%d "
                     "direct_output=%d direct_relay=%d "
                     "direct_time_offset=%.6fs",
                     TAG_POSE_PRIOR_TOPIC.c_str(), TAG_POSE_PRIOR_FACTOR_MODE.c_str(),
                     TAG_POSE_PRIOR_SYNC_TOLERANCE,
                     TAG_POSE_PRIOR_INPUT_TIME_OFFSET,
                     TAG_POSE_PRIOR_POSITION_SIGMA,
                     TAG_POSE_PRIOR_ROTATION_SIGMA * 180.0 / M_PI,
                     TAG_POSE_PRIOR_USE_MESSAGE_COVARIANCE,
                     TAG_POSE_PRIOR_MAX_TRANSLATION_ERROR,
                     TAG_POSE_PRIOR_MAX_ROTATION_ERROR * 180.0 / M_PI,
                     TAG_POSE_PRIOR_HUBER_DELTA,
                     TAG_POSE_PRIOR_CONFIDENCE_ENABLE,
                     TAG_POSE_PRIOR_SELF_CONFIDENCE_ENABLE,
                     TAG_POSE_PRIOR_COVARIANCE_CONFIDENCE_ENABLE,
                     TAG_POSE_PRIOR_TEMPORAL_CONFIDENCE_ENABLE,
                     TAG_POSE_PRIOR_TEMPORAL_WINDOW,
                     TAG_POSE_PRIOR_TEMPORAL_THRESHOLD,
                     TAG_POSE_PRIOR_TEMPORAL_MIN_SAMPLES,
                     TAG_POSE_PRIOR_TEMPORAL_HARD_REJECT_ENABLE,
                     TAG_POSE_PRIOR_TEMPORAL_HARD_REJECT_THRESHOLD,
                     TAG_POSE_PRIOR_VIO_CONSISTENCY_ENABLE,
                     TAG_POSE_PRIOR_VIO_CONSISTENCY_MIN_WINDOW_FRAMES,
                     TAG_POSE_PRIOR_SOFT_GATE_ENABLE,
                     TAG_POSE_PRIOR_SOFT_TRANSLATION_THRESHOLD,
                     TAG_POSE_PRIOR_SOFT_ROTATION_THRESHOLD * 180.0 / M_PI,
                     TAG_POSE_PRIOR_MAX_SIGMA_SCALE,
                     TAG_POSE_PRIOR_CONFIDENCE_HARD_REJECT_TRANSLATION,
                     TAG_POSE_PRIOR_CONFIDENCE_HARD_REJECT_ROTATION * 180.0 / M_PI,
                     TAG_POSE_PRIOR_HEALTH_LOG_ENABLE,
                     TAG_POSE_PRIOR_HEALTH_LOG_PATH.c_str(),
                     TAG_POSE_PRIOR_MAP_ALIGNMENT_REFINE_ENABLE,
                     TAG_POSE_PRIOR_MAP_ALIGNMENT_REFINE_MIN_PAIRS,
                     TAG_POSE_PRIOR_MAP_ALIGNMENT_REFINE_MAX_PAIR_ERROR,
                     TAG_POSE_PRIOR_MAP_ALIGNMENT_REFINE_ALPHA,
                     TAG_POSE_PRIOR_MAP_ALIGNMENT_REFINE_MAX_TRANSLATION_STEP,
                     TAG_POSE_PRIOR_MAP_ALIGNMENT_REFINE_MAX_ROTATION_STEP * 180.0 / M_PI,
                     TAG_POSE_PRIOR_STATE_CORRECTION_ENABLE,
                     TAG_POSE_PRIOR_STATE_CORRECTION_SCOPE.c_str(),
                     TAG_POSE_PRIOR_STATE_CORRECTION_ALPHA,
                     TAG_POSE_PRIOR_STATE_CORRECTION_ROTATION_ALPHA,
                     TAG_POSE_PRIOR_STATE_CORRECTION_MAX_TRANSLATION_STEP,
                     TAG_POSE_PRIOR_STATE_CORRECTION_MAX_ROTATION_STEP * 180.0 / M_PI,
                     TAG_POSE_PRIOR_FUSION_CORRECTION_ENABLE,
                     TAG_POSE_PRIOR_FUSION_CORRECTION_REPLACE_ABSOLUTE_ENABLE,
                     TAG_POSE_PRIOR_FUSION_CORRECTION_OUTPUT_ENABLE,
                     TAG_POSE_PRIOR_FUSION_CORRECTION_NEAREST_ENABLE,
                     TAG_POSE_PRIOR_FUSION_CORRECTION_NEAREST_MAX_DT,
                     TAG_POSE_PRIOR_FUSION_CORRECTION_RAW_PRIOR_ENABLE,
                     TAG_POSE_PRIOR_FUSION_POSITION_ENABLE,
                     TAG_POSE_PRIOR_FUSION_POSITION_OUTPUT_ENABLE,
                     TAG_POSE_PRIOR_FUSION_POSITION_VIO_ANCHOR_ENABLE,
                     TAG_POSE_PRIOR_FUSION_POSITION_TAG_SIGMA,
                     TAG_POSE_PRIOR_FUSION_POSITION_ANCHOR_SIGMA,
                     TAG_POSE_PRIOR_FUSION_POSITION_VIO_SIGMA,
                     TAG_POSE_PRIOR_FUSION_POSITION_RELATIVE_SIGMA,
                     TAG_POSE_PRIOR_FUSION_POSITION_RELATIVE_MAX_DT,
                     TAG_POSE_PRIOR_FUSION_POSITION_RELATIVE_MAX_STEP,
                     TAG_POSE_PRIOR_FUSION_CORRECTION_TAG_SIGMA,
                     TAG_POSE_PRIOR_FUSION_CORRECTION_ZERO_SIGMA,
                     TAG_POSE_PRIOR_FUSION_CORRECTION_SMOOTH_SIGMA,
                     TAG_POSE_PRIOR_FUSION_CORRECTION_SMOOTH_MAX_DT,
                     TAG_POSE_PRIOR_FUSION_CORRECTION_MAX_ABS,
                     TAG_POSE_PRIOR_FUSION_CORRECTION_VELOCITY_ENABLE,
                     TAG_POSE_PRIOR_FUSION_CORRECTION_VELOCITY_MAX_DT,
                     TAG_POSE_PRIOR_FUSION_CORRECTION_VELOCITY_POSITION_SIGMA,
                     TAG_POSE_PRIOR_FUSION_CORRECTION_VELOCITY_SIGMA,
                     TAG_POSE_PRIOR_FUSION_CORRECTION_VELOCITY_ZERO_SIGMA,
                     TAG_POSE_PRIOR_FUSION_CORRECTION_VELOCITY_MAX_ABS,
                     TAG_POSE_PRIOR_MOTION_ENABLE,
                     TAG_POSE_PRIOR_MOTION_MAX_DT,
                     TAG_POSE_PRIOR_MOTION_POSITION_SIGMA,
                     TAG_POSE_PRIOR_MOTION_VELOCITY_SIGMA,
                     TAG_POSE_PRIOR_BRIDGE_ENABLE,
                     TAG_POSE_PRIOR_BRIDGE_MAX_GAP,
                     TAG_POSE_PRIOR_BRIDGE_POSITION_SIGMA,
                     TAG_POSE_PRIOR_BRIDGE_SHAPE_WEIGHT,
                     TAG_POSE_PRIOR_CARRY_ENABLE,
                     TAG_POSE_PRIOR_CARRY_MAX_GAP,
                     TAG_POSE_PRIOR_CARRY_POSITION_SIGMA,
                     TAG_POSE_PRIOR_NORMALIZED_WEIGHT_ENABLE,
                     TAG_POSE_PRIOR_NORMALIZED_SCALE_VISUAL_ENABLE,
                     TAG_POSE_PRIOR_NORMALIZED_SCALE_IMU_ENABLE,
                     TAG_POSE_PRIOR_NORMALIZED_TAG_GAIN,
                     TAG_POSE_PRIOR_NORMALIZED_VIO_CONFIDENCE,
                     TAG_POSE_PRIOR_NORMALIZED_REFERENCE_TAG_WEIGHT,
                     TAG_POSE_PRIOR_NORMALIZED_MIN_TAG_WEIGHT,
                     TAG_POSE_PRIOR_NORMALIZED_MIN_VIO_WEIGHT,
                     TAG_POSE_PRIOR_OUTPUT_FRAME_LAG,
                     TAG_POSE_PRIOR_OUTPUT_DELAY,
                     TAG_POSE_PRIOR_OUTPUT_TIME_OFFSET,
                     TAG_POSE_PRIOR_OUTPUT_DEDUPLICATE_ENABLE,
                     TAG_POSE_PRIOR_OUTPUT_CORRECTION_ENABLE,
                     TAG_POSE_PRIOR_OUTPUT_CORRECTION_ALPHA,
                     TAG_POSE_PRIOR_OUTPUT_CORRECTION_MAX_MAP_JUMP,
                     TAG_POSE_PRIOR_VINS_INFORMED_OUTPUT_ENABLE,
                     TAG_POSE_PRIOR_VINS_INFORMED_WINDOW,
                     TAG_POSE_PRIOR_VINS_INFORMED_POSITION_THRESHOLD,
                     TAG_POSE_PRIOR_VINS_INFORMED_MIN_SAMPLES,
                     TAG_POSE_PRIOR_VINS_INFORMED_FIT_WINDOW,
                     TAG_POSE_PRIOR_VINS_INFORMED_MIN_PAIRS,
                     TAG_POSE_PRIOR_VINS_INFORMED_CONSISTENCY_THRESHOLD,
                     TAG_POSE_PRIOR_VINS_INFORMED_MIN_KEEP_RATIO,
                     TAG_POSE_PRIOR_VINS_INFORMED_MAX_FIT_RMSE_FOR_GATE,
                     TAG_POSE_PRIOR_VINS_INFORMED_INTERP_MAX_SUPPORT,
                     TAG_POSE_PRIOR_OUTPUT_CORRECTION_REFERENCE_ALPHA,
                     TAG_POSE_PRIOR_EXTERNAL_FUSER_OUTPUT,
                     TAG_POSE_PRIOR_DIRECT_OUTPUT,
                     TAG_POSE_PRIOR_DIRECT_RELAY_OUTPUT,
                     TAG_POSE_PRIOR_DIRECT_OUTPUT_TIME_OFFSET);
        }
    }

    depth_config = configPath + "/" +((std::string) fsSettings["depth_config"]);

    std::string cam0Calib;
    fsSettings["cam0_calib"] >> cam0Calib;
    std::string cam0Path = configPath + "/" + cam0Calib;
    CAM_NAMES.resize(2);

    CAM_NAMES[0] = cam0Path;

    if(NUM_OF_CAM == 2)
    {
        STEREO = 1;
        std::string cam1Calib;
        fsSettings["cam1_calib"] >> cam1Calib;
        std::string cam1Path = configPath + "/" + cam1Calib; 
        
        CAM_NAMES[1] = cam1Path;

        cv::Mat cv_T;
        fsSettings["body_T_cam1"] >> cv_T;
        Eigen::Matrix4d T;
        cv::cv2eigen(cv_T, T);
        RIC[1] = T.block<3, 3>(0, 0);
        TIC[1] = T.block<3, 1>(0, 3);
        fsSettings["publish_rectify"] >> PUB_RECTIFY;
    }

    INIT_DEPTH = 5.0;
    BIAS_ACC_THRESHOLD = 0.1;
    BIAS_GYR_THRESHOLD = 0.1;

    TD = fsSettings["td"];
    ESTIMATE_TD = fsSettings["estimate_td"];
    if (ESTIMATE_TD)
        ROS_INFO_STREAM("Unsynchronized sensors, online estimate time offset, initial td: " << TD);
    else
        ROS_INFO_STREAM("Synchronized sensors, fix time offset: " << TD);

    ROW = fsSettings["image_height"];
    WIDTH = fsSettings["image_width"];
    SHOW_WIDTH = fsSettings["show_width"];
    ROS_INFO("ROW: %d COL: %d ", ROW, WIDTH);

    if(!USE_IMU)
    {
        ESTIMATE_EXTRINSIC = 0;
        ESTIMATE_TD = 0;
        printf("no imu, fix extrinsic param; no time offset calibration\n");
    }
    if(PUB_RECTIFY)
    {
        cv::Mat rectify_left;
        cv::Mat rectify_right;
        fsSettings["cam0_rectify"] >> rectify_left;
        fsSettings["cam1_rectify"] >> rectify_right;
        cv::cv2eigen(rectify_left, rectify_R_left);
        cv::cv2eigen(rectify_right, rectify_R_right);

    }

    //fsSettings.release();
}

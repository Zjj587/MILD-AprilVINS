# MILD packaging, 2026-12-01: CMake compatibility and CPU defaults.
cmake_minimum_required(VERSION 3.5)
project(vins)

set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_FLAGS "-std=c++14 -fopenmp")
#-DEIGEN_USE_MKL_ALL")
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall -g")

option(ENABLE_BACKWARD "Enable optional backward-cpp stack traces" OFF)
option(ENABLE_VWORKS "Enable optional NVIDIA VisionWorks" OFF)
option(DETECT_CUDA "Detect and use CUDA-capable OpenCV" OFF)
# SET("OpenCV_DIR"  "/usr/local/share/OpenCV/")

find_package(OpenMP REQUIRED)

find_package(catkin REQUIRED COMPONENTS
    message_generation
    message_runtime
    roscpp
    std_msgs
    geometry_msgs
    nav_msgs
    tf
    cv_bridge
    camera_models
    image_transport
    nodelet
    message_filters
    sensor_msgs
    visualization_msgs
)

if(ENABLE_BACKWARD)
    find_path(BACKWARD_INCLUDE_DIR backward.hpp)
    if(BACKWARD_INCLUDE_DIR)
        add_definitions(-D USE_BACKWARD)
        include_directories(${BACKWARD_INCLUDE_DIR})
        set(LIBDW "dw")
    else()
        message(WARNING "backward.hpp not found; building without backward-cpp stack trace support")
        set(LIBDW "")
    endif()
else()
    set(LIBDW "")
endif()

if(DETECT_CUDA)
    find_package(CUDA)
    if (CUDA_FOUND)
        message("CUDA detected, automatically USE OpenCV with CUDA support")
        add_definitions(-D USE_CUDA)
        set(LIBSGM "sgm")
        # find_package(OpenCV 3.4 REQUIRED cudaimgproc)
        find_package(OpenCV REQUIRED cudaimgproc)
    else()
        message(STATUS "CUDA not detected; using CPU OpenCV")
        set(LIBSGM "")
        # find_package(OpenCV 3.4 REQUIRED )
        find_package(OpenCV REQUIRED )
    endif()
else()
    message(STATUS "CUDA disabled; using CPU OpenCV")
    set(LIBSGM "")
    # find_package(OpenCV 3 REQUIRED )
    find_package(OpenCV REQUIRED )
endif()


if(ENABLE_VWORKS)
    find_package(VisionWorks REQUIRED)
    #Set path to visionworks sample here
    # include_directories(
        # /home/xuhao/VisionWorks-1.6-Samples/nvxio/include
    # )
    # link_directories(/home/xuhao/VisionWorks-1.6-Samples/libs/x86_64/linux/release/)
    add_definitions(-DWITH_VWORKS)
else()
endif()

find_package(Ceres REQUIRED)


include_directories(${catkin_INCLUDE_DIRS} ${CERES_INCLUDE_DIRS})

set(CMAKE_MODULE_PATH ${PROJECT_SOURCE_DIR}/cmake)
find_package(Eigen3)

include_directories(
    include
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIR}
  ${OpenCV_INCLUDE_DIRS}
  ${VisionWorks_INCLUDE_DIRS}
)

message(STATUS "OpenCV library status:")
message(STATUS "    version: ${OpenCV_VERSION}")
message(STATUS "    libraries: ${OpenCV_LIBS}")
message(STATUS "    include path: ${OpenCV_INCLUDE_DIRS}")
message(STATUS "    catkin libraries: ${catkin_LIBRARIES}")
#catkin_package()

add_message_files(
    FILES
    VIOKeyframe.msg
    FlattenImages.msg
    TagDetection.msg
    TagDetectionArray.msg
)

generate_messages(
    DEPENDENCIES
    geometry_msgs
    std_msgs
    sensor_msgs
)

catkin_package()

add_library(stereo_depth SHARED
    src/depth_generation/depth_estimator.cpp
    src/depth_generation/stereo_matching.cpp
    src/depth_generation/depth_camera_manager.cpp
    src/depth_generation/color_disparity_graph.cpp
    src/depth_generation/stereo_online_calib.cpp
)

set(VINS_FRONTEND_SOURCES
    src/featureTracker/feature_tracker.cpp
    src/featureTracker/feature_tracker_fisheye.cpp
    src/featureTracker/feature_tracker_pinhole.cpp
)

if(CUDA_FOUND)
    list(APPEND VINS_FRONTEND_SOURCES
        src/featureTracker/feature_tracker_fisheye_cuda.cpp
    )
endif()

if(CUDA_FOUND AND ENABLE_VWORKS)
    list(APPEND VINS_FRONTEND_SOURCES
        src/featureTracker/feature_tracker_fisheye_vworks.cpp
        src/featureTracker/vworks_feature_tracker.cpp
    )
endif()

add_library(vins_frontend SHARED ${VINS_FRONTEND_SOURCES})


add_library(vins_factors_lib SHARED
    src/factor/pose_local_parameterization.cpp
    src/factor/projectionTwoFrameOneCamFactor.cpp
    src/factor/projectionTwoFrameTwoCamFactor.cpp
    src/factor/projectionOneFrameTwoCamFactor.cpp
    src/factor/tag_center_projection_factor.cpp
    src/factor/tag_projection_factor.cpp
    src/factor/tag_pose_prior_factor.cpp
    src/factor/tag_body_pose_prior_factor.cpp
    src/factor/tag_fusion_correction_factor.cpp
    src/factor/tag_relative_position_factor.cpp
    src/factor/tag_motion_prior_factor.cpp
    src/factor/tag_velocity_prior_factor.cpp
    src/factor/tag_pose_bridge_factor.cpp
)

add_library(vins_lib SHARED
    src/estimator/feature_manager.cpp
    src/factor/marginalization_factor.cpp
    src/utility/utility.cpp
    src/utility/visualization.cpp
    src/utility/CameraPoseVisualization.cpp
    src/utility/ros_utility.cpp
    src/initial/solve_5pts.cpp
    src/initial/initial_aligment.cpp
    src/initial/initial_sfm.cpp
    src/initial/initial_ex_rotation.cpp
)


add_library(vins_params_lib src/estimator/parameters.cpp)

add_library(estimator_lib SHARED
    src/estimator/estimator.cpp
    src/estimator/estimator_vins_only.cpp
    src/estimator/estimator_tag.cpp
    src/tag/tag_map.cpp
)

add_library(fisheyeNode_lib SHARED
     src/fisheyeNode.cpp)

target_link_libraries(vins_lib ${catkin_LIBRARIES} ${OpenCV_LIBS} ${CERES_LIBRARIES} ${LIBDW})
target_link_libraries(vins_factors_lib ${catkin_LIBRARIES} ${CERES_LIBRARIES})
target_link_libraries(vins_params_lib ${catkin_LIBRARIES} ${OpenCV_LIBS} ${CERES_LIBRARIES} ${LIBDW})
add_dependencies(vins_lib vins_generate_messages_cpp)
target_link_libraries(stereo_depth ${catkin_LIBRARIES} ${OpenCV_LIBS} ${VisionWorks_LIBRARIES} ${LIBSGM} ${LIBDW})
target_link_libraries(vins_frontend ${catkin_LIBRARIES} ${OpenCV_LIBS} ${VisionWorks_LIBRARIES} ${LIBDW} OpenMP::OpenMP_CXX)
target_link_libraries(estimator_lib vins_params_lib vins_lib vins_factors_lib stereo_depth ${catkin_LIBRARIES} ${OpenCV_LIBS} ${VisionWorks_LIBRARIES} ${CERES_LIBRARIES} ${LIBDW})
target_link_libraries(fisheyeNode_lib ${catkin_LIBRARIES} ${OpenCV_LIBS} ${VisionWorks_LIBRARIES} ${LIBDW} OpenMP::OpenMP_CXX)
add_dependencies(fisheyeNode_lib vins_generate_messages_cpp)


#add_executable(vins_node src/rosNodeTest.cpp)
#target_link_libraries(vins_node vins_lib estimator_lib vins_frontend stereo_depth vins_factors_lib vins_params_lib)

add_executable(vins_node_fisheye src/rosNodeFisheye.cpp)
target_link_libraries(vins_node_fisheye vins_lib fisheyeNode_lib estimator_lib vins_frontend stereo_depth vins_factors_lib vins_params_lib)
add_dependencies(vins_node_fisheye vins_generate_messages_cpp)

add_library(vins_nodelet_lib src/rosNodelet.cpp)
target_link_libraries(vins_nodelet_lib vins_lib fisheyeNode_lib estimator_lib vins_frontend stereo_depth vins_factors_lib vins_params_lib OpenMP::OpenMP_CXX)
add_dependencies(vins_nodelet_lib vins_generate_messages_cpp)

if(CATKIN_ENABLE_TESTING)
    catkin_add_gtest(tag_factor_test test/tag_factor_test.cpp)
    if(TARGET tag_factor_test)
        target_link_libraries(tag_factor_test vins_factors_lib ${CERES_LIBRARIES})
    endif()
    catkin_add_gtest(imu_clock_test test/imu_clock_test.cpp)
    if(TARGET imu_clock_test)
        target_link_libraries(imu_clock_test estimator_lib vins_frontend
            vins_lib vins_factors_lib vins_params_lib stereo_depth ${catkin_LIBRARIES})
    endif()
endif()

# SPDX-License-Identifier: GPL-3.0-only
# Build the unmodified BSD-licensed detector sources used by AprilVINS.
cmake_minimum_required(VERSION 3.16)
project(aprilvins_apriltag VERSION 3.1.0 LANGUAGES C)
find_package(Threads REQUIRED)
file(GLOB COMMON_SOURCES CONFIGURE_DEPENDS common/*.c)
add_library(apriltag SHARED
    apriltag.c apriltag_pose.c apriltag_quad_thresh.c tagCustom48h12.c
    ${COMMON_SOURCES})
target_include_directories(apriltag PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(apriltag PRIVATE Threads::Threads m)
set_target_properties(apriltag PROPERTIES
    C_STANDARD 99 C_STANDARD_REQUIRED YES VERSION 3.1.0 SOVERSION 3)

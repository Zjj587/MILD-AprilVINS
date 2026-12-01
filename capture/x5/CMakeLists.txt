# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Zhang Junjie and MILD contributors.
cmake_minimum_required(VERSION 3.16)
project(mild_x5_capture VERSION 0.1.0 LANGUAGES CXX)

if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU" AND CMAKE_CXX_COMPILER_VERSION VERSION_LESS 9)
  message(FATAL_ERROR "Use GCC 9 or newer (set -DCMAKE_CXX_COMPILER=g++-9 or a newer compiler)")
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
find_package(Threads REQUIRED)

option(X5_BUILD_RECORDER "Build the recorder against the external CameraSDK" ON)
set(CAMERA_SDK_ROOT "$ENV{CAMERA_SDK_ROOT}" CACHE PATH "Extracted Insta360 CameraSDK directory")

if(X5_BUILD_RECORDER)
  if(NOT EXISTS "${CAMERA_SDK_ROOT}/include/camera/camera.h")
    message(FATAL_ERROR
      "CameraSDK is an external dependency and is not included in this repository.\n"
      "Apply at https://www.insta360.com/sdk/apply and download after approval at https://www.insta360.com/sdk/record\n"
      "Set CAMERA_SDK_ROOT to the extracted directory containing include/camera/camera.h and lib/libCameraSDK.so")
  endif()
  find_library(CAMERA_SDK_LIBRARY NAMES CameraSDK PATHS "${CAMERA_SDK_ROOT}/lib" NO_DEFAULT_PATH)
  if(NOT CAMERA_SDK_LIBRARY)
    message(FATAL_ERROR "CameraSDK library not found in CAMERA_SDK_ROOT/lib. Use the headers and library from the same Linux CameraSDK package.")
  endif()
  add_executable(x5_capture src/x5_capture.cpp)
  target_include_directories(x5_capture SYSTEM PRIVATE "${CAMERA_SDK_ROOT}/include")
  target_link_libraries(x5_capture PRIVATE "${CAMERA_SDK_LIBRARY}" Threads::Threads)
  target_compile_options(x5_capture PRIVATE -Wall -Wextra -Wpedantic)
  set_target_properties(x5_capture PROPERTIES BUILD_RPATH "${CAMERA_SDK_ROOT}/lib")
endif()

include(CTest)
if(BUILD_TESTING)
  add_executable(recording_writer_test tests/recording_writer_test.cpp)
  target_link_libraries(recording_writer_test PRIVATE Threads::Threads)
  target_compile_options(recording_writer_test PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME recording_writer COMMAND recording_writer_test "${CMAKE_CURRENT_BINARY_DIR}/writer-test")
  find_package(Python3 3.8 COMPONENTS Interpreter REQUIRED)
  add_test(NAME recording_validator COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_check_recording.py")
  set_tests_properties(recording_validator PROPERTIES ENVIRONMENT "PYTHONDONTWRITEBYTECODE=1")
  if(X5_BUILD_RECORDER)
    add_test(NAME recorder_cli COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_cli.py" "$<TARGET_FILE:x5_capture>")
    set_tests_properties(recorder_cli PROPERTIES ENVIRONMENT "PYTHONDONTWRITEBYTECODE=1")
  endif()
endif()

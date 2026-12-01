# Optional VINS-Fisheye backend

This directory provides the modified ROS 1 VINS-Fisheye source: fisheye feature tracking, IMU preintegration, sliding-window optimization, marginalization, and AprilTag factors with pose-prior admission controls. It is available alongside the [standalone offline pipeline](../aprilvins/README.md).

**The default `python3 -m aprilvins` command does not require or invoke VINS-Fisheye.** Use this directory to run the feature-based backend or develop comparisons between the two routes. Runtime independence does not establish that removing VINS-Fisheye preserves the paper's accuracy; that requires a matched evaluation.

## Source layout

```text
ros1/
├── src/camera_models/      # Fisheye projection and calibration models
├── src/vins_estimator/    # ROS package: vins
│   ├── src/featureTracker/
│   ├── src/estimator/     # Sliding window and tag admission/fusion
│   ├── src/factor/        # Visual, inertial, tag and marginalization factors
│   ├── src/tag/           # Tag map and measurements
│   └── test/tag_factor_test.cpp
├── config/               # CPU X5 profile and optional tag-prior settings
├── build.sh
├── prepare_run.py
└── export_tum.py
```

## Build

Use Ubuntu 20.04 with ROS 1 Noetic, a C++14 compiler, Eigen 3, OpenCV 4, Ceres 1.14, Boost, and OpenMP. The source uses Ceres' local-parameterization API, which was [removed in Ceres 2.2](https://ceres-solver.readthedocs.io/latest/version_history.html); newer versions are not a drop-in replacement. The CPU build does not need CUDA, VisionWorks, CameraSDK, or TagSLAM.

With the ROS Noetic package repository configured, the system dependencies are:

```bash
sudo apt install build-essential cmake libeigen3-dev libopencv-dev libgtest-dev \
  libceres-dev libboost-filesystem-dev libboost-program-options-dev \
  libboost-system-dev ros-noetic-ros-base ros-noetic-cv-bridge \
  ros-noetic-image-transport ros-noetic-nodelet ros-noetic-message-filters \
  ros-noetic-tf ros-noetic-visualization-msgs
```

From the repository root, choose a build location on your data drive:

```bash
export VINS_WS="$DATA_ROOT/vins_ws"
bash ros1/build.sh "$VINS_WS"
source "$VINS_WS/devel/setup.bash"
catkin_make -C "$VINS_WS" --source "$PWD/ros1/src" \
  run_tests_vins -j2
catkin_test_results "$VINS_WS/build/test_results"
```

The build defaults to two jobs. Set `JOBS`, `CC`, and `CXX` if needed. For CMake 4, the script supplies the compatibility setting required by ROS Noetic's CMake files. Build outputs stay in `VINS_WS`.

## Replay an X5 recording

The input is the same `session_001_input/` package used by the default pipeline. In the Python environment configured for that pipeline, prepare a new run directory:

```bash
python3 ros1/prepare_run.py \
  --input "$DATA_ROOT/session_001_input" \
  --offline-result "$DATA_ROOT/session_001_result" \
  --output "$DATA_ROOT/session_001_vins"
```

This uses the offline run's **visual initialization** (`work/initialization/tag_prior.tum` and `tag_map.npz`) as estimated body-pose priors and a fixed tag map. It checks that the recording and calibration hashes match. It does not use the final offline trajectory or any ground truth. The map was estimated from the complete recording, so this replay is an offline integration route, not the paper's causal mapping procedure.

To run **visual–inertial odometry without tag priors**, omit `--offline-result` and choose another output directory. No offline processing run is needed for that mode. Neither mode silently substitutes a tag-only trajectory for VINS output.

In a ROS terminal, start the estimator and trajectory recorder:

```bash
source /opt/ros/noetic/setup.bash
source "$VINS_WS/devel/setup.bash"
export ROS_HOME="$DATA_ROOT/ros-home"
roslaunch "$DATA_ROOT/session_001_vins/run.launch"
```

In another ROS terminal, replay after the estimator prints `waiting for image and imu` and the recorder has subscribed:

```bash
source /opt/ros/noetic/setup.bash
bash "$DATA_ROOT/session_001_vins/replay.sh"
```

Replay defaults to 0.25× recorded time to allow CPU processing. Set `REPLAY_RATE` to change it. This controls playback speed; it is not the trajectory output frequency. After playback ends, wait for the estimator to finish processing, then press **Ctrl-C** in the launch terminal to close the output bag. Use a new run directory for each replay; rerunning a prepared directory can overwrite its results.

Back in the Python environment, export the tag-assisted result:

```bash
python3 ros1/export_tum.py \
  --bag "$DATA_ROOT/session_001_vins/results/odometry.bag" \
  --topic /vins_estimator/tag_odometry \
  --output "$DATA_ROOT/session_001_vins/trajectory.tum"
```

For the mode without tags, select `/vins_estimator/odometry` instead. `run.json` records the mode, input hashes, and export topic. The exporter preserves timestamps and gaps; it does not fill missing poses or impose a 10 Hz time grid.

## Frames, timing, and tuning

- TUM columns are `timestamp tx ty tz qx qy qz qw`, with seconds and meters. Both topics describe the **IMU/body origin**, not the robot TCP.
- `/vins_estimator/odometry` uses VINS' local `world` frame. `/vins_estimator/tag_odometry` uses the visual initializer's anchor-tag map. It becomes available after VIO initialization and map alignment, so the output can start later than the input recording.
- Image, prior, and exported pose stamps use the input's relative camera clock. VINS reads `td` from the input calibration for IMU association; the bridge does not apply an additional time shift.
- The CPU profile processes every second input frame. Actual output coverage depends on initialization, tracking, and processing speed. It is not a guaranteed completion rate.
- `x5_cpu.yaml` retains the historical VINS IMU weights, which are 100× the released measured noise values. These estimator settings are separate from the physical sensor calibration. `tag_priors.yaml` enables pose-prior confidence checks and disables direct relay and output-only corrections.

The supplied profiles and bridge make the backend usable with the current input format. They are not a frozen configuration for reproducing every paper table. Compare accuracy with the same recordings, body-to-TCP transform, clock alignment, association rules, and independent reference trajectory.

## Attribution

The imported source derives from VINS-Fisheye and [VINS-Fusion](https://github.com/HKUST-Aerial-Robotics/VINS-Fusion), including their camera-model code derived from [camodocal](https://github.com/hengli/camodocal). We thank their authors and retain the source notices and [GPL v3 license](LICENSE). [SOURCE.json](SOURCE.json) records the imported revision and per-file hashes. AprilVINS tag factors and integration changes are included in this source tree; historical machine-specific experiment scripts are not required for the replay above.

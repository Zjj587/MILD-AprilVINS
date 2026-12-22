# Towards Accurate End-Effector Localization for UMI-Style Robotic Manipulation Teaching

<p align="center">
  <a href="https://arxiv.org/abs/2610.09857"><img src="https://img.shields.io/badge/arXiv-2610.09857-b31b1b.svg" alt="Paper on arXiv"></a>
  <a href="https://mild-web.github.io/"><img src="https://img.shields.io/badge/Project-Website-2563eb.svg" alt="Project website"></a>
  <a href="https://youtu.be/o09cuMD9CmE"><img src="https://img.shields.io/badge/Video-YouTube-ff0000.svg" alt="Video on YouTube"></a>
  <a href="#license--citation"><img src="https://img.shields.io/badge/License-GPL--3.0%20%2B%20MIT-64748b.svg" alt="Code licenses: GPL v3 and MIT"></a>
</p>

<p align="center">
  <a href="assets/images/mild-workspace.jpg"><img src="assets/images/mild-workspace-wide.png" alt="MILD experimental workspace with a robot arm and four AprilTag markers" width="900"></a>
</p>

**Localize a handheld manipulation interface in an AprilTag workspace.**
MILD is the dataset; AprilVINS estimates the trajectory. Choose where to begin:

| I have... | Next step |
| --- | --- |
| An Insta360 X5 and a workspace | [Print tags and record](#2-prepare-your-data) |
| A prepared recording | [Run AprilVINS offline](#3-run-aprilvins) |
| A trajectory to interpret | [Check coverage and convergence](#check-the-output) |

The default `trajectory.tum` describes the IMU in the anchor tag frame.
For a tool-tip trajectory, apply your calibrated body-to-TCP transform.

## 1. Overview

**MILD** is a Manipulation-Interface Localization Dataset for robot demonstration collection. It contains real-world and simulated recordings for studying trajectory accuracy and temporal coverage.

**AprilVINS** is an AprilTag-assisted visual-inertial localization method. It combines fisheye images, IMU measurements, and tag geometry estimated within each recording to recover trajectories in marker-equipped workspaces.

This repository provides AprilTag setup, Insta360 X5 recording and calibration tools, a standalone offline tag–IMU processing route, and the modified [VINS-Fisheye ROS 1 backend](ros1/README.md). The guide below uses the offline route; VINS-Fisheye is available separately for feature-based visual–inertial processing and tag-prior fusion.

We also release the [Insta360 X5 reference calibration](capture/x5/calibration/x5_1920/README.md): dual-fisheye camera intrinsics, camera–IMU extrinsics, the pipeline's time-offset setting, and IMU noise parameters measured from a two-hour static recording. The files include their source reports and can be used directly with the input-preparation tools below.

## 2. Prepare Your Data

Clone the repository before following the recording and processing commands:

```bash
git clone https://github.com/Zjj587/MILD-AprilVINS.git
cd MILD-AprilVINS
```

### 2.1 Set Up AprilTags

Print **`tagCustom48h12`** tags with the **[AprilTag PDF generator](https://mild-web.github.io/#print-apriltags)**. Choose the number of tags to suit your setup.

1. **Choose a quantity and generate the PDF.** Set **Tag count** to the number you need and click **Generate PDF**. Tags receive consecutive IDs starting at 0, with one tag per A4 page.
2. **Print at actual size.** Use A4 paper and select **100% / Actual size** in the print dialog. Turn off **Fit to page** or other automatic scaling, and keep the complete tag pattern uncropped. Check the printed dimensions below before recording.
3. **Place the tags.** Mount them on small stands or attach them to flat, fixed surfaces around the workspace. Keep them flat and stationary throughout the recording. Check that tags remain in the camera's field of view over the intended motion, including near the manipulation area.

| Dimension | Expected value at 100% print scale |
| --- | --- |
| Complete printed tag pattern | 180 × 180 mm |
| Central detection border | 108 × 108 mm |
| Tag side length used for pose estimation | **0.108 m** |

The detector uses the central detection border to define tag size. Verify the physical print scale before collecting data so that the printed geometry matches the size used for pose estimation.

The paper's four-tag demonstration uses IDs **0–3**. Its [example PDF](assets/apriltags/tagCustom48h12_count_00004_A4.pdf) is available for reproducing that setup.

### 2.2 Set Up Insta360 X5 and Record

Use the [X5 capture tool and recording guide](capture/x5/README.md) to save video, IMU samples, exposure metadata, and packet timestamps directly to a Linux computer. The MIT-licensed capture tool builds independently of ROS and AprilVINS.

Use Linux with a C++17 compiler (GCC **9+**), CMake **3.16+**, Python **3.8–3.11**, and FFmpeg. On Ubuntu 20.04 or 22.04, install the system dependencies with:

```bash
sudo apt update
sudo apt install build-essential cmake python3 python3-venv python3-pip ffmpeg
```

CameraSDK is an external dependency. [Apply for the SDK](https://www.insta360.com/sdk/apply), then [sign in to download it](https://www.insta360.com/sdk/record) after approval. Extract the Linux CameraSDK outside this repository and set `CAMERA_SDK_ROOT` to the directory containing `include/` and `lib/`. Build from the repository root:

```bash
export CAMERA_SDK_ROOT="/absolute/path/to/CameraSDK"
cmake -S capture/x5 -B build/x5 \
  -DCMAKE_BUILD_TYPE=Release \
  -DCAMERA_SDK_ROOT="$CAMERA_SDK_ROOT"
cmake --build build/x5 --parallel 2
```

Connect the powered-on X5 with a USB data cable and select **Android phone control** on the camera. Choose a data directory on a drive with enough free space, then record and check a session:

```bash
export DATA_ROOT="/path/on/your/data/drive/mild-recordings"
mkdir -p "$DATA_ROOT"
./build/x5/x5_capture discover
./build/x5/x5_capture record --out "$DATA_ROOT/session_001" --duration 60
python3 capture/x5/check_recording.py "$DATA_ROOT/session_001" --probe-video
```

Use a new session directory each time. `--duration 0` records until **Ctrl-C**. The recorder requests both sensors without in-camera stitching and preserves the SDK data and timestamps.

Next, prepare the **sensor input for AprilVINS**. Install the conversion dependencies once. The command below uses our included [X5 reference calibration](capture/x5/calibration/x5_1920/README.md) for unstitched 3840 × 1920 video. For another calibrated setup, point `CALIBRATION_DIR` to your own files; see the [calibration format](capture/x5/README.md#calibration-files). Verify calibration on your device when reproducing accuracy-sensitive results.

```bash
python3 -m venv .venv
source .venv/bin/activate
python3 -m pip install -r capture/x5/requirements-input.txt

export CALIBRATION_DIR="$PWD/capture/x5/calibration/x5_1920"
python3 capture/x5/prepare_input.py "$DATA_ROOT/session_001" \
  --calibration-dir "$CALIBRATION_DIR" \
  --out "$DATA_ROOT/session_001_input"
```

The converter splits the two fisheye views, associates decoded frames with their recorded SDK timestamps, converts IMU values to SI units, and validates the resulting bag. It preserves gaps in the recording. No robot or ground-truth trajectory is needed.

The completed input directory has this layout:

```text
session_001_input/
├── sensors.bag          # Stereo images and IMU, ready for AprilVINS preprocessing
├── calibration/
│   ├── cam0.yaml        # Left fisheye intrinsics
│   ├── cam1.yaml        # Right fisheye intrinsics
│   ├── camera_imu.yaml  # Camera-to-IMU transforms and time offset
│   └── imu.yaml         # Measured IMU noise parameters, when supplied
├── frames.csv          # Image timestamps and source-frame correspondence
├── imu.csv             # IMU timestamps, angular velocity and acceleration
├── input.json          # Topics, units, counts and calibration references
└── raw_metadata/       # Original recording metadata and sensor CSV files
```

| Topic in `sensors.bag` | ROS 1 message type | Data |
| --- | --- | --- |
| `/cam0/image_raw/compressed` | `sensor_msgs/CompressedImage` | Left fisheye, grayscale PNG; 1920 × 1920 for a 3840 × 1920 stream |
| `/cam1/image_raw/compressed` | `sensor_msgs/CompressedImage` | Right fisheye, same dimensions and timestamps as cam0 |
| `/imu0` | `sensor_msgs/Imu` | Angular velocity in rad/s; acceleration in m/s² |

Images and IMU share a relative SDK clock. The [input-format reference](capture/x5/README.md#6-resulting-input-format) specifies CSV columns, timestamp conventions, and how to recheck a saved package.

## 3. Run AprilVINS

The commands below run the standalone offline tag–IMU route. It optimizes a complete recording using tag observations and IMU measurements. The paper's natural-feature VIO frontend, fixed-lag sliding window, and marginalization are not part of this runner.

**VINS-Fisheye is optional for these commands:** no ROS or VINS-Fisheye build is needed. To run the included sliding-window backend, follow the [ROS 1 build and replay guide](ros1/README.md). The routes use different estimators; this runtime choice is not an accuracy ablation establishing that the backend can be omitted without affecting the paper's results.

### 3.1 Get the Code and Configure the Environment

Use the repository checkout from [Section 2](#2-prepare-your-data) and run the commands below from its root directory.

The [offline tag–IMU pipeline](aprilvins/README.md) runs on Linux with Python **3.8–3.11**, CMake **3.16+**, and a C compiler. It reads the input package from Section 2.2 directly; ROS and CameraSDK are not required for this processing step.

Activate the Python environment from Section 2.2, or create one, then install the processing dependencies and build the included AprilTag detector:

```bash
# If an environment has not been created yet:
python3 -m venv .venv
source .venv/bin/activate
python3 -m pip install -r aprilvins/requirements.txt

cmake -S third_party/apriltag -B build/apriltag -DCMAKE_BUILD_TYPE=Release
cmake --build build/apriltag --parallel 2
python3 -m aprilvins --help
```

### 3.2 Process Recordings and Export Trajectories

From the repository root, select the prepared input and a new output directory:

```bash
python3 -m aprilvins \
  --input "$DATA_ROOT/session_001_input" \
  --output "$DATA_ROOT/session_001_result"
```

The offline pipeline validates the sensor package, detects tags in both fisheye views, builds a tag map and visual pose initialization, then jointly optimizes the trajectory, tag map, velocity, IMU biases, and gravity. Initialization uses the current recording; no GT, historical trajectory, or pre-surveyed tag map is needed. Keep tags fixed and include views that connect them through overlapping observations.

The result directory contains:

```text
session_001_result/
├── trajectory.tum  # Estimated IMU/body poses
├── tag_map.json    # Refined tag poses in the same coordinate frame
├── report.json     # Convergence, timing, calibration and input provenance
└── work/           # Detections, visual initialization and per-stage solver logs
```

Each TUM row is `timestamp tx ty tz qx qy qz qw`. Translation is in **meters**; the pose maps the **IMU/body frame into the anchor tag frame**. Timestamps are the input package's relative device timestamps in seconds, not Unix time. The output interval is at most **0.1 s** (approximately 10 Hz); processing is offline, and its wall time is recorded separately. End-effector output requires your calibrated body-to-TCP transform: `T_anchor_tcp = T_anchor_body × T_body_tcp`.

The optimizer first refines the solution with stricter convergence tolerances, then tightens the IMU constraints. It exports the last converged stage and stops if a later stage fails to converge. A run whose first stage does not converge returns an error instead of a final trajectory. See the [method and output reference](aprilvins/README.md) for the fixed policies and intermediate files.

#### Check the Output

Inspect `report.json` for convergence, tag visibility, output coverage, and processing time. A completed time grid describes temporal coverage; it does not measure trajectory accuracy.

The [paper](https://arxiv.org/abs/2610.09857) reports millimeter-level SE(3)-aligned TCP-relative APE RMSE under its experimental configurations. Measuring this error for a recording requires the corresponding independent reference trajectory, body-to-TCP calibration, clock alignment, and evaluation protocol. The default export is the IMU trajectory; it does not apply a robot-specific TCP offset or time shift.

## Troubleshooting

| Message or symptom | What to check |
| --- | --- |
| `venv` reports that `ensurepip` is unavailable | Install your distribution's Python venv package, or use `virtualenv` to create the environment. |
| Input package validation fails | Run `python3 capture/x5/check_input.py INPUT_DIR`. Prepare a new package if files or calibration have changed. |
| AprilTag library not found | Build `third_party/apriltag`; use `--apriltag-library /path/to/libapriltag.so` for a non-default build directory. |
| No tags detected | Use `tagCustom48h12`, retain the full pattern, and check focus, exposure, and visibility in the unstitched views. |
| IMU gap exceeds 0.05 s | Inspect the reported interval in `imu.csv` and the original recording. Check USB stability and use a recording with continuous IMU data. |
| Tag map is disconnected | Include repeated views of multiple tags together so the recording connects the map. |
| Insufficient visual poses or a gap over 3 s | Keep a fixed tag in view more often and avoid motion blur or severe occlusion. |
| An optimization stage fails | Inspect `work/stages/stage*/solver.log` and `failure.json`, if present. Check print scale, calibration, and sensor synchronization. |
| Output directory already exists | Select a new directory; runs do not overwrite earlier results. |

## License & Citation

| Component | License |
| --- | --- |
| AprilVINS and other project code, unless separately marked | [GNU GPL v3](LICENSE) |
| Modified VINS-Fisheye backend under `ros1/` | [GNU GPL v3](ros1/LICENSE), with original source notices retained |
| X5 tools under `capture/x5/`, including source, tests, calibration files, and documentation | [MIT](capture/x5/LICENSE) |
| AprilTag C detector sources under `third_party/apriltag/` | [BSD 2-Clause](third_party/apriltag/LICENSE.md) |
| Insta360 CameraSDK, obtained separately | [Insta360 SDK license agreement](https://www.insta360.com/support/supportcourse?post_id=20734) |

The X5 capture tool is a separate executable that writes recording files for later processing. Its MIT license covers our capture code; it does not license the external CameraSDK. Obtain the SDK directly from Insta360 and use it under the vendor's terms.

Third-party components retain their applicable licenses and attribution. Dataset distribution terms are separate from the code licenses.

If you use MILD or AprilVINS in your work, please cite:

```bibtex
@article{zhang2026towards,
  title={Towards Accurate End-Effector Localization for UMI-Style Robotic Manipulation Teaching},
  author={Zhang, Junjie and Zhang, Deteng and Xu, Zhisong and Sun, Bo and Li, Liuyang and Tian, Yihong and Yin, Jie},
  journal={arXiv preprint arXiv:2610.09857},
  year={2026}
}
```

## Acknowledgments

We thank the authors of [VINS-Fisheye](https://github.com/xuhao1/VINS-Fisheye), [VINS-Fusion](https://github.com/HKUST-Aerial-Robotics/VINS-Fusion), and [AprilTag](https://github.com/AprilRobotics/apriltag) for their open-source code, and Insta360 for access to [CameraSDK](https://www.insta360.com/sdk/record).

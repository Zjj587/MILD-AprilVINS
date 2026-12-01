# Towards Accurate End-Effector Localization for UMI-Style Robotic Manipulation Teaching

<p align="center">
  <a href="https://arxiv.org/abs/2610.09857"><img src="https://img.shields.io/badge/arXiv-2610.09857-b31b1b.svg" alt="Paper on arXiv"></a>
  <a href="https://mild-web.github.io/"><img src="https://img.shields.io/badge/Project-Website-2563eb.svg" alt="Project website"></a>
  <a href="https://youtu.be/o09cuMD9CmE"><img src="https://img.shields.io/badge/Video-YouTube-ff0000.svg" alt="Video on YouTube"></a>
  <a href="#license--citation"><img src="https://img.shields.io/badge/License-GPL--3.0%20%2B%20MIT-64748b.svg" alt="Code licenses: GPL v3 and MIT"></a>
</p>

## 1. Overview

**MILD** is a Manipulation-Interface Localization Dataset for robot demonstration collection. It contains real-world and simulated recordings for studying trajectory accuracy and temporal coverage.

**AprilVINS** is an AprilTag-assisted visual-inertial localization method. It combines fisheye images, IMU measurements, and tag geometry estimated within each recording to recover trajectories in marker-equipped workspaces.

This repository guides readers through AprilTag setup, Insta360 X5 recording, and AprilVINS processing to reproduce the paper's reported millimeter-level localization results under the corresponding experimental conditions.

We also release the [Insta360 X5 reference calibration](capture/x5/calibration/x5_1920/README.md): dual-fisheye camera intrinsics, camera–IMU extrinsics, the pipeline's time-offset setting, and IMU noise parameters measured from a two-hour static recording. The files include their source reports and can be used directly with the input-preparation tools below.

## 2. Prepare Your Data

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

### 3.1 Get the Code and Configure the Environment

Get the repository:

```bash
git clone https://github.com/Zjj587/MILD-AprilVINS.git
cd MILD-AprilVINS
```

The X5 acquisition and input-preparation tools are available under [`capture/x5`](capture/x5/README.md). The AprilVINS estimator source and its tested setup commands are not yet included in this checkout. This section will document the estimator's supported environment, dependencies, build steps, and environment checks alongside its source release.

### 3.2 Process Recordings and Export Trajectories

The processing workflow is:

1. Select the input directory prepared in Section 2.2.
2. Load its sensor bag and matching calibration files.
3. Run AprilVINS with the corresponding configuration.
4. Export the estimated poses in TUM format and inspect the trajectory visualization.

The guide will specify the output coordinate frame, physical reference point, units, and timestamp convention. End-effector output requires the calibrated rigid transform from the estimated camera or IMU/body frame to the robot TCP.

Processing commands and example outputs will be added with the runnable pipeline.

#### Check the Reproduction Result

The [paper](https://arxiv.org/abs/2610.09857) reports millimeter-level SE(3)-aligned TCP-relative APE RMSE under its experimental configurations. Reproduction checks need the matching configuration, calibration, reference trajectory, and alignment protocol.

This part of the guide will provide a reference example, expected trajectory error and time completion, and the commands needed to compare the reproduced result.

## Troubleshooting

This section will cover missing input files, timestamp or synchronization problems, insufficient tag detections, and failed processing runs, with checks and remedies for each case.

## License & Citation

| Component | License |
| --- | --- |
| AprilVINS and other project code, unless separately marked | [GNU GPL v3](LICENSE) |
| X5 tools under `capture/x5/`, including source, tests, calibration files, and documentation | [MIT](capture/x5/LICENSE) |
| Insta360 CameraSDK, obtained separately | [Insta360 SDK license agreement](https://www.insta360.com/support/supportcourse?post_id=20734) |

The X5 capture tool is a separate executable that writes recording files for later processing. Its MIT license covers our capture code; it does not license the external CameraSDK. Obtain the SDK directly from Insta360 and use it under the vendor's terms.

Third-party components retain their applicable licenses and attribution. Dataset distribution terms are separate from the code licenses.

If you use MILD or AprilVINS in your work, please cite [Towards Accurate End-Effector Localization for UMI-Style Robotic Manipulation Teaching](https://arxiv.org/abs/2610.09857).

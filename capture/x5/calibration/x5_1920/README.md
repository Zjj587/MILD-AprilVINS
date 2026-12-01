<!-- SPDX-License-Identifier: MIT -->
# Insta360 X5 reference calibration

This profile provides the calibrated camera models and camera–IMU geometry used by the MILD / AprilVINS reference pipeline, together with measured IMU noise parameters. It is for **unstitched 3840 × 1920 dual-fisheye video**, split into two native **1920 × 1920** images, with nominal 30 Hz video and 500 Hz IMU delivery.

| File | Contents |
| --- | --- |
| [cam0.yaml](cam0.yaml) | POLYFISHEYE intrinsics for the left half of the video. |
| [cam1.yaml](cam1.yaml) | POLYFISHEYE intrinsics for the right half. |
| [camera_imu.yaml](camera_imu.yaml) | Camera-to-IMU rigid transforms and the shared time-offset setting used by AprilVINS. |
| [imu.yaml](imu.yaml) | Continuous-time accelerometer and gyroscope noise densities and bias random walks from a two-hour static recording. |
| [provenance.json](provenance.json) | Source-file hashes, recording mode, and parameter conventions. |

From the repository root, use the profile directly:

```bash
export CALIBRATION_DIR="$PWD/capture/x5/calibration/x5_1920"
python3 capture/x5/prepare_input.py "$DATA_ROOT/session_001" \
  --calibration-dir "$CALIBRATION_DIR" \
  --out "$DATA_ROOT/session_001_input"
```

The converter copies all four YAML files into the output package and records their hashes. Use this profile to reproduce the reference setup or as a starting point for another X5. For accuracy-sensitive work on another camera, verify its calibration in the same recording mode. A different image crop, resize, stabilization, or stitching mode changes the projection model.

## Geometry and timing

`body_T_cam0` and `body_T_cam1` follow `p_imu = body_T_camN * p_camN`. Translation is in meters. The camera-model coefficients and rigid transforms retain the reference pipeline's numerical values; `camera_name` labels distinguish the two cameras.

The shared pipeline setting is **`td = -0.00886767 s`**, with `t_imu = t_image + td`. Input preparation preserves the image timestamps and leaves application of `td` to the estimator. When changing the image timestamp source, recheck this offset.

The extrinsics originate from separate single-camera Kalibr sessions. Those sessions estimated time shifts of −0.00886767024 s for cam0 and +0.00116018970 s for cam1. They are recorded in the provenance rather than independently applied to the two halves of a shared video frame. The released shared `td` reproduces the AprilVINS setting; it is not a joint estimate of two identical per-camera delays.

## IMU noise parameters

The static recording contains **3,614,776 samples over 7,200.121 seconds**. Overlapping Allan deviation gives these continuous-time parameters:

| Parameter | Value | Unit |
| --- | --- | --- |
| Accelerometer noise density | 3.8801496152772447e−4 | (m/s²)/√Hz |
| Accelerometer bias random walk | 3.573741213938814e−5 | (m/s³)/√Hz |
| Gyroscope noise density | 4.795974058124318e−5 | (rad/s)/√Hz |
| Gyroscope bias random walk | 3.5708823835843872e−6 | (rad/s²)/√Hz |

These are measured sensor-noise priors. Estimator-specific weight inflation is separate. Initialize biases from each recording; a static accelerometer mean includes gravity and must not be subtracted as a calibrated bias. This release does not include an IMU scale-factor, axis-misalignment, or temperature model.

## Calibration evidence

The source [cam0](evidence/kalibr_cam0.txt) and [cam1](evidence/kalibr_cam1.txt) reports contain the fitted transforms, timing, and residuals. Both reports call their single camera `cam0`; the filenames here identify the corresponding half of the X5 video. They used omni-radtan camera models during camera–IMU calibration and report mean reprojection residuals of 1.7141 px and 2.5154 px, respectively. Those residuals describe those calibration fits, not a separate accuracy measurement of the released POLYFISHEYE intrinsics or an extrinsic uncertainty bound.

The [Allan summary](evidence/imu_allan.txt) records the static-data statistics and noise estimates. Together, these files document the origin of the reference parameters. The paper's millimeter-level trajectory errors are downstream localization results under its evaluation protocol, rather than a measurement of intrinsic or extrinsic calibration accuracy.

The calibration files and accompanying material are distributed under this module's [MIT License](../../LICENSE).

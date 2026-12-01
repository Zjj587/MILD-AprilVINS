<!-- SPDX-License-Identifier: MIT -->
# Record an Insta360 X5 session and prepare AprilVINS input

`x5_capture` saves the X5's USB preview bitstream, IMU samples, exposure metadata, and packet timestamps to a Linux computer. It uses the acquisition route from the MILD collection tools, with a standalone build and no ROS dependency. Run it from the command line; it does not open a live-view window or start an SD-card recording.

After recording, `prepare_input.py` converts these files into a stereo-image and IMU bag with matching calibration files for AprilVINS preprocessing. The converter runs offline and does not require CameraSDK or a ROS installation.

## 1. Get the SDK and build

This module targets **Insta360 CameraSDK 2.1.1.1 for Linux x86_64**. You also need a C++17 compiler (GCC 9 or newer), CMake 3.16 or newer, and Python 3.8 or newer. FFmpeg provides the video probe, playback, and frame inspection used during input preparation. On Ubuntu, the system packages are:

```bash
sudo apt update
sudo apt install build-essential cmake python3 python3-venv python3-pip ffmpeg
```

Obtain the Linux **Camera SDK** directly from Insta360:

1. Submit an [SDK application](https://www.insta360.com/sdk/apply) with your own Insta360 account and review the [SDK license agreement](https://www.insta360.com/support/supportcourse?post_id=20734).
2. After approval, [sign in to My SDKs](https://www.insta360.com/sdk/record) and download the Linux CameraSDK package for your computer's architecture. Existing approved users can go directly to this download page.
3. Extract the SDK outside this repository and keep its headers and library together.

This recorder uses CameraSDK; MediaSDK is not needed for raw capture. Consult the vendor's [SDK guide](https://onlinemanual.insta360.com/developer/en-us/resource/sdk) for the platform requirements of your SDK release.

Get this repository if you have not already cloned it:

```bash
git clone https://github.com/Zjj587/MILD-AprilVINS.git
cd MILD-AprilVINS
```

Set the SDK path to the directory that directly contains `include/camera/camera.h` and `lib/libCameraSDK.so`. Replace the example path below with your extracted directory:

```bash
export CAMERA_SDK_ROOT="/absolute/path/to/CameraSDK"
cmake -S capture/x5 -B build/x5 \
  -DCMAKE_BUILD_TYPE=Release \
  -DCAMERA_SDK_ROOT="$CAMERA_SDK_ROOT"
cmake --build build/x5 --parallel 2
(cd build/x5 && ctest --output-on-failure)
./build/x5/x5_capture --help
```

If your default compiler predates GCC 9, install a newer compiler and add `-DCMAKE_CXX_COMPILER=g++-9` (or its newer equivalent) when configuring a fresh build directory. Keep the SDK headers and library from the same release. The executable uses the configured SDK library location at runtime; if you move the SDK, configure a fresh build directory with its new location and rebuild. The SDK itself is not included in this repository.

## 2. Connect the X5

Power on the camera and connect it with a USB data cable. Select **Android phone control** in the USB connection menu on the camera. On the X5 this menu appears after connection, rather than in the normal settings menu. The desktop SDK connects over USB; see the vendor's [integration guide](https://onlinemanual.insta360.com/developer/en-us/resource/integration).

```bash
./build/x5/x5_capture discover
```

Discovery prints the serial number and firmware version of each detected X5. With multiple X5 cameras connected, pass `--serial SERIAL` to the recording command.

If the camera is not found, check the selected USB mode and cable, close other camera applications, and check USB permissions. For the `2e1a:0002` Android-control device used by the collection setup, an administrator can install the included rule:

```bash
lsusb -d 2e1a:0002
sudo install -m 0644 capture/x5/udev/99-mild-insta360.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
```

Reconnect the camera and select Android phone control again. The rule grants access to the active local user and the `plugdev` group; remote or headless users may need their administrator to configure group access. It applies only to that USB ID. If switching modes fails or the camera repeatedly disconnects, check power delivery; the vendor recommends stable 5 V / 3 A and suggests a powered hub for diagnosis.

## 3. Record

Choose a data directory with enough free space. Replace the example mount path; keep large recordings outside the source checkout.

```bash
export DATA_ROOT="/path/on/your/data/drive/mild-recordings"
mkdir -p "$DATA_ROOT"
./build/x5/x5_capture record \
  --out "$DATA_ROOT/session_001" \
  --duration 60
```

The session directory **must not exist**. Choose a new name for every recording. `--duration 60` stops after approximately 60 seconds of streaming; use `--duration 0` to record until **Ctrl-C**. Wait for the process to exit before disconnecting the camera. A nonzero exit code means the session needs inspection.

The recorder requests both sensors, no in-camera stitching, a `3840x1920p30` preview, a bitrate of `12000000` bits/s, IMU delivery enabled, and audio disabled. These are SDK requests. Firmware determines the delivered stream; inspect the saved dimensions with the checker below. The tool does not change exposure or ISO settings. The codec follows the camera's H.264/H.265 setting. The [vendor's integration guide](https://onlinemanual.insta360.com/developer/en-us/resource/integration) describes firmware restrictions on preview resolution, bitrate, and codec selection.

For a first session, make a short recording in a well-lit workspace with the printed tags fixed in place. Include a few seconds at rest and then move smoothly through the intended working area, keeping tags visible. Check that tag corners are sharp in playback before collecting longer demonstrations.

## 4. Check the saved files

```bash
python3 capture/x5/check_recording.py "$DATA_ROOT/session_001" \
  --probe-video \
  --json "$DATA_ROOT/session_001-check.json"
```

The checker reads the recording without changing it. `--json` writes a new report and refuses to overwrite an existing one. Exit code **0** means the structural checks passed, **1** means recording errors were found, and **2** indicates invalid arguments or a report-write error. Review `warnings` even when `ok` is `true`.

| File | Contents |
| --- | --- |
| `stream_0.h264` or `stream_0.h265` | Encoded bytes received from the SDK, without re-encoding. Other SDK stream indices get separate files. |
| `imu.csv` | `timestamp,ax,ay,az,gx,gy,gz,host_time_ns` |
| `exposure.csv` | `timestamp,exposure_time,host_time_ns` |
| `video_packets.csv` | `sdk_timestamp,stream_type,stream_index,size,host_time_ns` |
| `preview_param.txt` | SDK preview metadata, including crop information, codec, delay fields, and offsets. |
| `session.txt` | Camera/firmware identity, requested settings, host start/end times, counts, and completion status. |

The checker verifies required files, CSV columns, finite numeric values, timestamp ordering within each stream, and agreement between packet byte counts and video file sizes. For new recordings it also checks the completion flag and saved counts. `--probe-video` adds an FFmpeg probe of codec and dimensions; it does not decode every frame or prove that every expected frame arrived.

To inspect the imagery, open the saved stream with a compatible player, for example:

```bash
ffplay "$DATA_ROOT/session_001/stream_0.h264"
```

Use the `.h265` filename when that is what the camera produced. Preserve the original recording directory for processing.

### Timestamps and calibration

SDK timestamps and sensor values are saved in their native representation and units. `host_time_ns` is the computer's Unix time in nanoseconds at callback handling, not the sensor exposure time. The writer preserves double precision and performs no clock alignment, resampling, or IMU-axis conversion. A packet callback is not guaranteed to represent exactly one decoded frame, so packet counts alone do not establish frame rate or temporal coverage.

If the checker reports repeated exposure timestamps, inspect their precision before time alignment. Preserve the original timestamp values when copying or converting CSV files; reformatting a rounded value cannot recover its lost precision.

Camera intrinsics, camera-to-IMU extrinsics, and the time-offset calibration must match the device and image mode used for estimation. `preview_param.txt` preserves vendor metadata; it is not a substitute for that calibration. Raw recording does not require a robot or a GT trajectory. End-effector evaluation additionally needs the appropriate TCP transform and reference data.

Continue below to produce the sensor input package. Structural checks verify the data format and timing consistency; localization accuracy also depends on calibration, tag visibility, and the estimator configuration.

## 5. Prepare AprilVINS input

Use Python 3.8–3.12 for the conversion environment. Install its dependencies once, from the repository root:

```bash
python3 -m venv .venv
source .venv/bin/activate
python3 -m pip install -r capture/x5/requirements-input.txt
```

### Calibration files

The repository includes an [X5 reference calibration](calibration/x5_1920/README.md) with real camera-model parameters, camera–IMU transforms, timing, and IMU noise measurements. Use it for the reference setup, or provide your own device calibration in `CALIBRATION_DIR`. The three required **OpenCV YAML** files are:

| File | Required contents |
| --- | --- |
| `cam0.yaml` | Intrinsics for the **left half** of the recorded frame: `model_type: POLYFISHEYE`, `image_width`, `image_height`, and `projection_parameters`. |
| `cam1.yaml` | Intrinsics for the **right half**, using the same model and native image dimensions. |
| `camera_imu.yaml` | `body_T_cam0` and `body_T_cam1` as 4 × 4 `!!opencv-matrix` rigid transforms, plus `td` in seconds. |

The included profile also provides **`imu.yaml`**. When present, it is checked, copied to the output, and included in the calibration hashes. It contains `imu_topic`, `update_rate_hz`, `accelerometer_noise_density`, `accelerometer_random_walk`, `gyroscope_noise_density`, and `gyroscope_random_walk`. See the [profile guide](calibration/x5_1920/README.md#imu-noise-parameters) for values and units. The file is optional for sensor-bag preparation. These measurements are available to estimators that model IMU noise; the current offline tag–IMU runner uses fixed residual scales and does not derive a preintegration covariance from this file.

The projection parameters are `k2`, `k3`, `k4`, `k5`, `k6`, `k7`, `p1`, `p2`, `A11`, `A12`, `A22`, `u0`, and `v0`. Retain the full camera-model files, including any additional model settings. For the requested 3840 × 1920 stream, each camera calibration must describe a 1920 × 1920 image. The converter does not resize or rectify the images.

`body_T_camN` maps a point from camera N into the IMU frame (`T_imu_cam`); translations are in meters. `td` follows the estimator convention `t_imu = t_image + td` and must be calibrated using the same SDK video timestamp convention as this converter. If your calibration tool exports `T_cam_imu`, invert that transform before using it here. Match camera numbering and IMU axes to the recording; the converter preserves the SDK's IMU axes.

The reference profile targets unstitched dual-fisheye video with the original crop and image dimensions. Verify the calibration for accuracy-sensitive work with another device or recording mode. Vendor preview metadata does not replace camera calibration. The [profile guide](calibration/x5_1920/README.md) records the source fits and the shared time-offset convention used by the pipeline.

### Convert a recording

```bash
export CALIBRATION_DIR="$PWD/capture/x5/calibration/x5_1920"
python3 capture/x5/prepare_input.py "$DATA_ROOT/session_001" \
  --calibration-dir "$CALIBRATION_DIR" \
  --out "$DATA_ROOT/session_001_input"
```

Choose a new output directory. The converter reads the source recording without modifying it and checks the raw files before conversion. It associates decoded frame byte ranges with `video_packets.csv`, then splits each frame into synchronized left and right views. H.264 and H.265 streams are supported when this association is unambiguous and frames are not reordered. If the association fails, conversion stops instead of assigning timestamps from an assumed frame rate.

For an initial check on a long recording, add `--max-frames 30`. This prepares a prefix only; omit the option and choose a new output directory to prepare the full session. Lossless PNG images can make the output bag substantially larger than the encoded recording, so leave enough space on the output drive.

Input preparation keeps frames within the available IMU time span, including the calibrated `td` shift, and retains surrounding IMU samples. The count of any trimmed frames is recorded in `input.json`. At least two stereo pairs must remain. A failed conversion leaves an `INCOMPLETE.txt` marker in any output directory it created; fix the reported issue and use a new directory.

The final step validates every bag message against the timestamps, calibration, and counts. To repeat that check later:

```bash
python3 capture/x5/check_input.py "$DATA_ROOT/session_001_input"
```

Both preparation and checking return exit code **0** on success and **1** on a data or conversion error; invalid command-line arguments return **2**. Successful checking prints `"ok": true` with the stereo-frame and IMU counts.

## 6. Resulting input format

```text
session_001_input/
├── sensors.bag
├── calibration/
│   ├── cam0.yaml
│   ├── cam1.yaml
│   ├── camera_imu.yaml
│   └── imu.yaml             # Included when supplied, as in the reference profile
├── frames.csv
├── imu.csv
├── input.json
└── raw_metadata/
    ├── session.txt
    ├── preview_param.txt
    ├── video_packets.csv
    ├── exposure.csv
    └── imu.csv
```

**`sensors.bag`** is a ROS 1 bag containing these three topics:

| Topic | Message type | Payload |
| --- | --- | --- |
| `/cam0/image_raw/compressed` | `sensor_msgs/CompressedImage` | Left view, `frame_id: cam0`, `format: mono8; png compressed`. |
| `/cam1/image_raw/compressed` | `sensor_msgs/CompressedImage` | Right view, `frame_id: cam1`, identical timestamps to cam0. |
| `/imu0` | `sensor_msgs/Imu` | `frame_id: imu0`; angular velocity in rad/s, acceleration in m/s². Orientation is not supplied (`orientation_covariance[0] = -1`). |

Each image retains the native half-frame dimensions: 1920 × 1920 for a 3840 × 1920 stream. IMU acceleration is converted from the SDK's g units using **9.80665 m/s² per g**; angular velocity and axis order are preserved.

**`frames.csv`** has one row per stereo pair, and **`imu.csv`** has one row per IMU message:

```csv
frame_index,timestamp_ns,sdk_timestamp_ms,packet_index,packet_count,byte_offset,byte_size
```

```csv
timestamp_ns,wx,wy,wz,ax,ay,az
```

`frame_index` is the zero-based decoded frame index in the source video. `packet_index` is the zero-based data-row index in `video_packets.csv`; `packet_count`, `byte_offset`, and `byte_size` identify the source bytes. In the normalized IMU CSV, `wx,wy,wz` are in rad/s and `ax,ay,az` in m/s². The original IMU table, with SDK units and callback host times, remains under `raw_metadata/`.

**Timestamps use one relative device clock for both sensors.** SDK milliseconds are converted to integer nanoseconds, the earliest retained sensor timestamp is subtracted, and a common one-second offset is added to avoid zero timestamps. Thus `timestamp_ns = sdk_timestamp_ns - sdk_origin_ns + 1000000000`, with `sdk_origin_ns` recorded in `input.json`. Bag timestamps and message-header timestamps are identical. The output is not Unix time, and callback host times are not used to synchronize sensors.

Measured frame intervals and any gaps are preserved. The converter does not resample to 30 Hz, interpolate missing images, or apply the calibrated `td`; the estimator applies that offset once. Exposure timestamps remain in the original metadata rather than replacing the video packet clock.

**`input.json`** identifies format `aprilvins-ros1-input-v1` and records paths, topics, image dimensions, sample counts, the clock origin, `td`, calibration hashes, and source warnings. It also records the printing-guide preset: `tagCustom48h12`, detection-border size **0.108 m**. Calibration files are copied unchanged.

This directory is the sensor input for AprilVINS preprocessing. It contains no estimated trajectory and requires no ground-truth data. The estimator and trajectory-export commands are covered separately in the repository's [Run AprilVINS](../../README.md#3-run-aprilvins) section.

## Development

Run the file-writer and recording-validator tests without linking CameraSDK:

```bash
cmake -S capture/x5 -B build/x5-offline -DX5_BUILD_RECORDER=OFF
cmake --build build/x5-offline --parallel 2
(cd build/x5-offline && ctest --output-on-failure)
```

After installing the input-preparation dependencies, run the synthetic conversion tests:

```bash
python3 capture/x5/tests/test_prepare_input.py -v
```

## License

The source, tests, build files, USB rule, calibration assets, and documentation in `capture/x5/` are licensed under the [MIT License](LICENSE). This directory is separately licensed from the GPLv3 project code. The recorder runs as an independent executable and exchanges recording files with the processing pipeline; it does not link against the AprilVINS estimator.

Insta360 CameraSDK is an external dependency governed by the [vendor's SDK license agreement](https://www.insta360.com/support/supportcourse?post_id=20734). The MIT license grants no rights to the SDK. Obtain it through your own Insta360 account; the SDK headers, libraries, and vendor examples are not included in this repository.

<!-- SPDX-License-Identifier: MIT -->
# Record an Insta360 X5 session

`x5_capture` saves the X5's USB preview bitstream, IMU samples, exposure metadata, and packet timestamps to a Linux computer. It uses the acquisition route from the MILD collection tools, with a standalone build and no ROS dependency. Run it from the command line; it does not open a live-view window or start an SD-card recording.

## 1. Get the SDK and build

This module targets **Insta360 CameraSDK 2.1.1.1 for Linux x86_64**. You also need a C++17 compiler (GCC 9 or newer), CMake 3.16 or newer, and Python 3.8 or newer. Install FFmpeg for the optional video probe and playback. On Ubuntu, the system packages are:

```bash
sudo apt update
sudo apt install build-essential cmake python3 ffmpeg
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

This tool completes raw capture and structural inspection. AprilVINS preprocessing, calibration instructions, and trajectory export will be documented with the estimator release. Passing this check alone does not establish localization accuracy.

## Development

Run the file-writer and recording-validator tests without linking CameraSDK:

```bash
cmake -S capture/x5 -B build/x5-offline -DX5_BUILD_RECORDER=OFF
cmake --build build/x5-offline --parallel 2
(cd build/x5-offline && ctest --output-on-failure)
```

## License

The source, tests, build files, USB rule, and documentation in `capture/x5/` are licensed under the [MIT License](LICENSE). This directory is separately licensed from the GPLv3 project code. The recorder runs as an independent executable and exchanges recording files with the processing pipeline; it does not link against the AprilVINS estimator.

Insta360 CameraSDK is an external dependency governed by the [vendor's SDK license agreement](https://www.insta360.com/support/supportcourse?post_id=20734). The MIT license grants no rights to the SDK. Obtain it through your own Insta360 account; the SDK headers, libraries, and vendor examples are not included in this repository.

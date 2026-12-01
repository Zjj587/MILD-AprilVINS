#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Zhang Junjie and MILD contributors.
"""Validate an AprilVINS sensor-input package, including every bag message."""
import argparse
import hashlib
import json
from pathlib import Path

try:
    from .input_format import (FORMAT, FRAME_FIELDS, IMAGE_TOPICS,
                               IMU_FIELDS, IMU_TOPIC, calibration_files, calibration_info,
                               dependency_error, increasing, milliseconds_to_ns, read_csv)
except ImportError:  # Also support direct execution from the recording guide.
    from input_format import (FORMAT, FRAME_FIELDS, IMAGE_TOPICS,
                              IMU_FIELDS, IMU_TOPIC, calibration_files, calibration_info,
                              dependency_error, increasing, milliseconds_to_ns, read_csv)


def check_input(directory):
    import cv2
    import numpy as np
    from rosbags.rosbag1 import Reader
    from rosbags.typesys import Stores, get_typestore

    root = Path(directory).resolve()
    if (root / "INCOMPLETE.txt").exists():
        raise ValueError("This package was left incomplete; prepare a new output directory")
    manifest = json.loads((root / "input.json").read_text())
    if manifest.get("format") != FORMAT:
        raise ValueError("Unsupported input package format")
    if manifest.get("bag") != "sensors.bag" or manifest.get("frames") != "frames.csv" or manifest.get("imu") != "imu.csv":
        raise ValueError("Unexpected data paths in input.json")
    if manifest.get("image_topics") != list(IMAGE_TOPICS) or manifest.get("imu_topic") != IMU_TOPIC:
        raise ValueError("Unexpected topics in input.json")
    if manifest.get("time", {}).get("td_applied") is not False:
        raise ValueError("Camera/IMU td must remain in calibration, not be applied twice")
    if manifest["time"].get("unit") != "ns" or manifest["time"].get("start_offset_ns") != 1000000000:
        raise ValueError("Unexpected timestamp units or origin convention")
    if manifest.get("image_encoding") != "mono8; png compressed":
        raise ValueError("Unexpected image encoding in input.json")
    if manifest.get("tag_family") != "tagCustom48h12" or manifest.get("tag_size_m") != 0.108:
        raise ValueError("Expected the tag family and size from the printing guide")
    size = (int(manifest["image_width"]), int(manifest["image_height"]))
    info = calibration_info(root / "calibration", size)
    if info["td_s"] != manifest["time"]["td_s"]:
        raise ValueError("Time-offset calibration differs from input.json")
    files = calibration_files(root / "calibration")
    if set(manifest["calibration"]) != set(files) or set(manifest["calibration_sha256"]) != set(files):
        raise ValueError("Calibration manifest does not match the supplied files")
    for name in files:
        if manifest["calibration"].get(name) != "calibration/" + name:
            raise ValueError("Unexpected calibration path")
        if hashlib.sha256((root / "calibration" / name).read_bytes()).hexdigest() != manifest["calibration_sha256"][name]:
            raise ValueError("Calibration changed after preparation: " + name)
    frames = read_csv(root / "frames.csv", FRAME_FIELDS)
    imu = read_csv(root / "imu.csv", IMU_FIELDS)
    times = [int(row["timestamp_ns"]) for row in frames]
    imu_times = [int(row["timestamp_ns"]) for row in imu]
    increasing(times, "Images")
    increasing(imu_times, "IMU")
    td_ns = round(info["td_s"] * 1000000000)
    if (min(times[0], imu_times[0]) <= 0 or
            imu_times[0] > times[0] + min(0, td_ns) or
            imu_times[-1] < times[-1] + max(0, td_ns)):
        raise ValueError("IMU timestamps do not bracket all images")
    expected_times = [milliseconds_to_ns(row["sdk_timestamp_ms"]) - manifest["time"]["sdk_origin_ns"] + 1000000000 for row in frames]
    if times != expected_times:
        raise ValueError("Image timestamps do not preserve the SDK clock")
    if len(frames) < 2:
        raise ValueError("Need at least two stereo frames")
    if len(frames) != manifest["stereo_frames"] or len(imu) != manifest["imu_samples"]:
        raise ValueError("Manifest counts do not match CSV files")
    if not np.isfinite([[float(row[key]) for key in IMU_FIELDS[1:]] for row in imu]).all():
        raise ValueError("Non-finite IMU values")
    store = get_typestore(Stores.ROS1_NOETIC)
    counts = {topic: 0 for topic in (*IMAGE_TOPICS, IMU_TOPIC)}
    previous = -1
    with Reader(root / "sensors.bag") as bag:
        if {c.topic for c in bag.connections} != set(counts):
            raise ValueError("Bag must contain exactly two compressed image topics and /imu0")
        for connection in bag.connections:
            expected_type = "sensor_msgs/msg/Imu" if connection.topic == IMU_TOPIC else "sensor_msgs/msg/CompressedImage"
            if connection.msgtype != expected_type:
                raise ValueError("Unexpected message type on " + connection.topic)
        for connection, stamp, data in bag.messages():
            if stamp < previous:
                raise ValueError("Bag timestamps go backwards")
            previous = stamp
            topic = connection.topic
            index = counts[topic]
            counts[topic] += 1
            message = store.deserialize_ros1(data, connection.msgtype)
            header_ns = message.header.stamp.sec * 1000000000 + message.header.stamp.nanosec
            if header_ns != stamp:
                raise ValueError("Bag timestamp and message header disagree")
            if topic in IMAGE_TOPICS:
                camera = IMAGE_TOPICS.index(topic)
                if connection.msgtype != "sensor_msgs/msg/CompressedImage" or index >= len(times) or stamp != times[index]:
                    raise ValueError("Image topic does not match frames.csv")
                if message.header.frame_id != "cam%d" % camera or message.format != "mono8; png compressed":
                    raise ValueError("Unexpected image encoding or camera frame")
                image = cv2.imdecode(message.data, cv2.IMREAD_UNCHANGED)
                if image is None or image.shape != (size[1], size[0]) or image.dtype != np.uint8:
                    raise ValueError("Invalid image payload or dimensions")
            else:
                if connection.msgtype != "sensor_msgs/msg/Imu" or index >= len(imu_times) or stamp != imu_times[index]:
                    raise ValueError("IMU topic does not match imu.csv")
                if message.header.frame_id != "imu0" or message.orientation_covariance[0] != -1:
                    raise ValueError("Unexpected IMU frame or orientation status")
                values = [getattr(message.angular_velocity, k) for k in "xyz"] + [getattr(message.linear_acceleration, k) for k in "xyz"]
                expected = [float(imu[index][key]) for key in IMU_FIELDS[1:]]
                if not np.allclose(values, expected, rtol=1e-12, atol=1e-12):
                    raise ValueError("IMU values differ between CSV and bag")
    if counts != {IMAGE_TOPICS[0]: len(frames), IMAGE_TOPICS[1]: len(frames), IMU_TOPIC: len(imu)}:
        raise ValueError("Bag message counts do not match the input manifest")
    return {"ok": True, "stereo_frames": len(frames), "imu_samples": len(imu),
            "image_size": list(size), "topics": counts}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    args = parser.parse_args()
    try:
        print(json.dumps(check_input(args.directory), indent=2))
    except ImportError as error:
        parser.exit(1, dependency_error(error) + "\n")
    except Exception as error:
        parser.exit(1, "Input check failed: " + str(error) + "\n")


if __name__ == "__main__":
    main()

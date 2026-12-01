# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Zhang Junjie and MILD contributors.
"""Shared schema checks for the AprilVINS sensor-input package."""
import csv
from decimal import Decimal, InvalidOperation
from pathlib import Path

FORMAT = "aprilvins-ros1-input-v1"
IMAGE_TOPICS = ("/cam0/image_raw/compressed", "/cam1/image_raw/compressed")
IMU_TOPIC = "/imu0"
FRAME_FIELDS = ["frame_index", "timestamp_ns", "sdk_timestamp_ms", "packet_index",
                "packet_count", "byte_offset", "byte_size"]
IMU_FIELDS = ["timestamp_ns", "wx", "wy", "wz", "ax", "ay", "az"]
CALIBRATION_FILES = ("cam0.yaml", "cam1.yaml", "camera_imu.yaml")
OPTIONAL_CALIBRATION_FILES = ("imu.yaml",)
IMU_NOISE_FIELDS = ("accelerometer_noise_density", "accelerometer_random_walk",
                    "gyroscope_noise_density", "gyroscope_random_walk")


def calibration_files(directory):
    return CALIBRATION_FILES + tuple(name for name in OPTIONAL_CALIBRATION_FILES
                                    if (Path(directory) / name).is_file())


def milliseconds_to_ns(value):
    try:
        number = Decimal(str(value)) * 1000000
    except InvalidOperation as error:
        raise ValueError("Invalid SDK timestamp: " + str(value)) from error
    if not number.is_finite() or number < 0 or number != number.to_integral_value():
        raise ValueError("SDK timestamps must be nonnegative milliseconds representable in nanoseconds")
    return int(number)


def nanoseconds_to_ms(value):
    return format(Decimal(value) / 1000000, "f")


def read_csv(path, fields=None):
    with Path(path).open(newline="", encoding="utf-8") as stream:
        reader = csv.DictReader(stream)
        if fields is not None and reader.fieldnames != fields:
            raise ValueError(str(path) + ": unexpected CSV columns")
        rows = list(reader)
    if not rows or any(None in row or None in row.values() for row in rows):
        raise ValueError(str(path) + ": empty table or malformed rows")
    return rows


def increasing(values, label):
    if not values or any(b <= a for a, b in zip(values, values[1:])):
        raise ValueError(label + ": timestamps must be strictly increasing")


def calibration_info(directory, image_size=None):
    import cv2
    import numpy as np

    directory = Path(directory)
    sizes = []
    for filename in CALIBRATION_FILES:
        path = directory / filename
        if not path.is_file():
            raise ValueError("Missing calibration file: " + str(path))
        storage = cv2.FileStorage(str(path), cv2.FILE_STORAGE_READ)
        try:
            if not storage.isOpened():
                raise ValueError("Cannot read OpenCV YAML calibration: " + str(path))
            if filename != "camera_imu.yaml":
                if storage.getNode("model_type").string() != "POLYFISHEYE":
                    raise ValueError(filename + ": expected the AprilVINS POLYFISHEYE model")
                size = tuple(int(storage.getNode(key).real()) for key in ("image_width", "image_height"))
                if min(size) <= 0 or (image_size is not None and size != tuple(image_size)):
                    raise ValueError(filename + ": calibration dimensions do not match the split image")
                projection = storage.getNode("projection_parameters")
                keys = ["k2", "k3", "k4", "k5", "k6", "k7", "p1", "p2", "A11", "A12", "A22", "u0", "v0"]
                if any(projection.getNode(key).empty() or not np.isfinite(projection.getNode(key).real()) for key in keys):
                    raise ValueError(filename + ": missing or non-finite projection parameters")
                if projection.getNode("A11").real() <= 0 or projection.getNode("A22").real() <= 0:
                    raise ValueError(filename + ": focal parameters must be positive")
                sizes.append(size)
            else:
                for key in ("body_T_cam0", "body_T_cam1"):
                    matrix = storage.getNode(key).mat()
                    if matrix is None or matrix.shape != (4, 4) or not np.isfinite(matrix).all():
                        raise ValueError(filename + ": " + key + " must be a finite 4x4 matrix")
                    rotation = matrix[:3, :3]
                    if not (np.allclose(matrix[3], [0, 0, 0, 1], atol=1e-7) and
                            np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-4) and
                            np.isclose(np.linalg.det(rotation), 1, atol=1e-4)):
                        raise ValueError(filename + ": " + key + " is not a rigid transform")
                node = storage.getNode("td")
                if node.empty() or not np.isfinite(node.real()):
                    raise ValueError(filename + ": a calibrated td value is required")
                td = node.real()
        finally:
            storage.release()
    if sizes[0] != sizes[1]:
        raise ValueError("Both cameras must use matching split-image dimensions")
    result = {"image_width": sizes[0][0], "image_height": sizes[0][1], "td_s": td}
    noise_path = directory / "imu.yaml"
    if noise_path.exists():
        storage = cv2.FileStorage(str(noise_path), cv2.FILE_STORAGE_READ)
        try:
            if not storage.isOpened() or storage.getNode("imu_topic").string() != IMU_TOPIC:
                raise ValueError("imu.yaml: expected IMU topic " + IMU_TOPIC)
            noise = {}
            for key in ("update_rate_hz",) + IMU_NOISE_FIELDS:
                node = storage.getNode(key)
                value = node.real()
                if node.empty() or not np.isfinite(value) or value <= 0:
                    raise ValueError("imu.yaml: " + key + " must be finite and positive")
                noise[key] = value
            result["imu_noise"] = noise
        finally:
            storage.release()
    return result


def dependency_error(error):
    return ("Missing preparation dependency: %s. Install with: python3 -m pip install "
            "-r capture/x5/requirements-input.txt" % error)

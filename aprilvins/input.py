# SPDX-License-Identifier: GPL-3.0-only
# Copyright (c) 2026 Zhang Junjie and MILD contributors.
"""Adapt the public X5 sensor package to the offline estimator."""
import json
import time

import cv2
import numpy as np
from rosbags.rosbag1 import Reader
from rosbags.typesys import Stores, get_typestore

from capture.x5.check_input import check_input
from capture.x5.input_format import FRAME_FIELDS, IMAGE_TOPICS, IMU_FIELDS, read_csv
from .detector import TagDetector


def load_imu(path):
    """Check gaps in integer nanoseconds before converting solver times to seconds."""
    rows = read_csv(path, IMU_FIELDS)
    time_ns = np.array([int(row["timestamp_ns"]) for row in rows], dtype=np.int64)
    if len(time_ns) < 2 or np.any(np.diff(time_ns) <= 0):
        raise ValueError("At least two strictly increasing IMU timestamps are required")
    gaps_ns = np.diff(time_ns)
    gap_index = int(np.argmax(gaps_ns))
    max_gap_ns = int(gaps_ns[gap_index])
    if max_gap_ns > 50_000_000:
        raise ValueError(
            f"IMU gap of {max_gap_ns * 1e-9:.9f} s at input time "
            f"{time_ns[gap_index] * 1e-9:.9f}–{time_ns[gap_index + 1] * 1e-9:.9f} s "
            "exceeds 0.05 s; check the recording"
        )
    imu = {
        "t": time_ns.astype(np.float64) * 1e-9,
        "gyro": np.array([[float(row[key]) for key in ("wx", "wy", "wz")] for row in rows]),
        "acc": np.array([[float(row[key]) for key in ("ax", "ay", "az")] for row in rows]),
    }
    return imu, max_gap_ns * 1e-9


def extract(directory, output, library, threads=4):
    started = time.monotonic()
    print("Checking sensor package...", flush=True)
    imu, max_gap = load_imu(directory / "imu.csv")
    validation = check_input(directory)
    manifest = json.loads((directory / "input.json").read_text())
    for camera in (0, 1):
        storage = cv2.FileStorage(
            str(directory / "calibration" / f"cam{camera}.yaml"), cv2.FILE_STORAGE_READ
        )
        try:
            projection = storage.getNode("projection_parameters")
            if any(projection.getNode(key).real() != 0 for key in ("p1", "p2")):
                raise ValueError("The offline POLYFISHEYE model requires p1=p2=0")
        finally:
            storage.release()
    frames = read_csv(directory / "frames.csv", FRAME_FIELDS)
    frame_ns = [int(row["timestamp_ns"]) for row in frames]
    if len(frames) < 10:
        raise ValueError("At least 10 synchronized stereo frames are required")
    frame_index = {stamp: index for index, stamp in enumerate(frame_ns)}
    detections = []
    detector = TagDetector(library, threads=threads)
    store = get_typestore(Stores.ROS1_NOETIC)
    try:
        with Reader(directory / "sensors.bag") as bag:
            connections = [c for c in bag.connections if c.topic in IMAGE_TOPICS]
            for connection, stamp, data in bag.messages(connections=connections):
                camera = IMAGE_TOPICS.index(connection.topic)
                frame = frame_index[stamp]
                message = store.deserialize_ros1(data, connection.msgtype)
                gray = cv2.imdecode(message.data, cv2.IMREAD_GRAYSCALE)
                for tag, hamming, corners in detector.detect(gray):
                    detections.append((frame, camera, tag, hamming, corners))
                if camera == 1 and ((frame + 1) % 100 == 0 or frame + 1 == len(frames)):
                    print(
                        f"Detecting tags: {frame + 1}/{len(frames)} frames, "
                        f"{len(detections)} observations",
                        flush=True,
                    )
    finally:
        detector.close()
    if not detections:
        raise ValueError(
            "No tagCustom48h12 tags detected; check tag family, print scale and visibility"
        )
    obs = {
        "frame_t": np.array(frame_ns, dtype=np.float64) * 1e-9,
        "pixels": np.stack([row[4] for row in detections]),
    }
    for column, key in enumerate(("frame", "camera", "tag", "hamming")):
        obs[key] = np.array([row[column] for row in detections], dtype=np.int64)
    np.savez_compressed(output / "observations.npz", **obs)
    np.savez_compressed(output / "imu.npz", **imu)
    summary = {
        **validation,
        "tag_observations": len(detections),
        "tag_ids": np.unique(obs["tag"]).tolist(),
        "tag_observed_frame_fraction": len(np.unique(obs["frame"])) / len(frames),
        "maximum_imu_gap_s": max_gap,
        "detector": {
            "family": "tagCustom48h12",
            "quad_decimate": 2.0,
            "max_hamming": 1,
            "threads": threads,
            "refine_edges": True,
        },
        "elapsed_s": time.monotonic() - started,
    }
    return obs, manifest, summary

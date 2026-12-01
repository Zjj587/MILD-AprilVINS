#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""Prepare a ROS 1 replay from the public X5 input, optionally with visual priors."""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import shlex
import shutil
import sys
import xml.etree.ElementTree as ET

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from capture.x5.check_input import check_input
from capture.x5.input_format import FRAME_FIELDS, read_csv


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def read_settings(path):
    storage = cv2.FileStorage(str(path), cv2.FILE_STORAGE_READ)
    if not storage.isOpened():
        raise ValueError(f"Cannot read OpenCV YAML: {path}")
    values = {}
    for key in storage.root().keys():
        node = storage.getNode(key)
        values[key] = (
            node.string() if node.isString() else (node.mat() if node.isMap() else node.real())
        )
    storage.release()
    return values


def read_poses(path):
    poses = np.loadtxt(path, ndmin=2)
    if (
        poses.shape[1] != 8
        or len(poses) < 2
        or not np.isfinite(poses).all()
        or np.any(np.diff(poses[:, 0]) <= 0)
        or poses[0, 0] <= 0
    ):
        raise ValueError(f"Expected increasing, finite TUM body poses: {path}")
    norms = np.linalg.norm(poses[:, 4:8], axis=1)
    if np.any(np.abs(norms - 1) > 1e-3):
        raise ValueError(f"Non-unit quaternion in {path}")
    poses[:, 4:8] /= norms[:, None]
    return poses


def write_prior_bag(path, poses, frame):
    from rosbags.rosbag1 import Writer
    from rosbags.typesys import Stores, get_typestore

    store = get_typestore(Stores.ROS1_NOETIC)
    types = store.types

    def obj(name, *args):
        return types[name](*args)

    covariance = np.diag([0.01**2] * 3 + [np.deg2rad(3.0) ** 2] * 3).ravel()
    with Writer(path) as bag:
        connection = bag.add_connection("/tag_pose_prior", "nav_msgs/msg/Odometry", typestore=store)
        for sequence, row in enumerate(poses):
            stamp = round(row[0] * 1e9)
            pose = obj(
                "geometry_msgs/msg/Pose",
                obj("geometry_msgs/msg/Point", *row[1:4]),
                obj("geometry_msgs/msg/Quaternion", *row[4:8]),
            )
            zero = lambda: obj("geometry_msgs/msg/Vector3", 0.0, 0.0, 0.0)
            message = obj(
                "nav_msgs/msg/Odometry",
                obj(
                    "std_msgs/msg/Header",
                    sequence,
                    obj("builtin_interfaces/msg/Time", stamp // 10**9, stamp % 10**9),
                    frame,
                ),
                "body",
                obj("geometry_msgs/msg/PoseWithCovariance", pose, covariance),
                obj(
                    "geometry_msgs/msg/TwistWithCovariance",
                    obj("geometry_msgs/msg/Twist", zero(), zero()),
                    np.zeros(36),
                ),
            )
            # Deliver the precomputed prior just before the corresponding image.
            # Its header remains at camera time; no td or evaluation shift is applied.
            bag.write(
                connection,
                max(1, stamp - 1_000_000),
                store.serialize_ros1(message, message.__msgtype__),
            )


def prepare(directory, output, result=None):
    directory, output = directory.resolve(), output.resolve()
    if output.exists():
        raise ValueError("Output already exists; choose a new run directory")
    validation = check_input(directory)
    manifest = json.loads((directory / "input.json").read_text())
    names = [
        "input.json",
        "frames.csv",
        "imu.csv",
        "sensors.bag",
        *manifest["calibration"].values(),
    ]
    hashes = {name: sha256(directory / name) for name in names}
    settings = read_settings(HERE / "config/x5_cpu.yaml")
    settings.update(read_settings(directory / "calibration/camera_imu.yaml"))
    frames = np.array(
        [int(row["timestamp_ns"]) for row in read_csv(directory / "frames.csv", FRAME_FIELDS)],
        dtype=np.int64,
    )
    mode, prior, maps, anchor = "vio", None, None, None
    prior_hashes = {}
    if result is not None:
        result = result.resolve()
        if (result / "INCOMPLETE.txt").exists():
            raise ValueError("The offline result is incomplete")
        report = json.loads((result / "report.json").read_text())
        if report.get("format") != "aprilvins-result-v1" or report.get("input_sha256") != hashes:
            raise ValueError("Offline result and input do not match (sensor/calibration hashes)")
        initialization = result / "work/initialization"
        prior = read_poses(initialization / "tag_prior.tum")
        if not np.isin(np.rint(prior[:, 0] * 1e9).astype(np.int64), frames).all():
            raise ValueError("Visual prior timestamps do not match the input images")
        with np.load(initialization / "tag_map.npz", allow_pickle=False) as data:
            maps = {int(key): matrix.copy() for key, matrix in zip(data["ids"], data["poses"])}
        if not maps or any(p.shape != (4, 4) or not np.isfinite(p).all() for p in maps.values()):
            raise ValueError("Invalid visual tag map")
        anchor = int(report["initialization"]["anchor_tag_id"])
        if anchor not in maps:
            raise ValueError("Anchor is absent from the visual tag map")
        mode = "tag-prior-vio"
        prior_hashes = {
            name: sha256(initialization / name) for name in ("tag_prior.tum", "tag_map.npz")
        }
        settings.update(read_settings(HERE / "config/tag_priors.yaml"))

    output.mkdir(parents=True)
    incomplete = output / "INCOMPLETE.txt"
    incomplete.write_text("Replay preparation did not finish.\n")
    shutil.copytree(directory / "calibration", output / "calibration")
    (output / "results").mkdir()
    settings.update(
        {
            "output_path": str(output / "results"),
            "pose_graph_save_path": str(output / "results/pose_graph"),
            "cam0_calib": "calibration/cam0.yaml",
            "cam1_calib": "calibration/cam1.yaml",
        }
    )
    bags = [str(directory / "sensors.bag")]
    if prior is not None:
        frame = f"tag{anchor}_map"
        settings.update(
            {
                "tag_map_file": str(output / "tag_map.yaml"),
                "tag_map_output": str(output / "results/tag_map.yaml"),
                "tag_map_frame": frame,
                "tag_pose_prior_health_log_path": str(output / "results/tag_health.csv"),
            }
        )
        lines = ["%YAML:1.0", "---", "tags:"]
        for tag, pose in sorted(maps.items()):
            values = [*pose[:3, 3], *Rotation.from_matrix(pose[:3, :3]).as_quat()]
            lines += [
                f"  - id: {tag}",
                f"    size: {manifest['tag_size_m']}",
                "    fixed: 1",
                "    pose: [" + ", ".join(format(float(v), ".17g") for v in values) + "]",
            ]
        (output / "tag_map.yaml").write_text("\n".join(lines) + "\n")
        write_prior_bag(output / "tag_priors.bag", prior, frame)
        bags.append(str(output / "tag_priors.bag"))

    storage = cv2.FileStorage(str(output / "vins.yaml"), cv2.FILE_STORAGE_WRITE)
    for key, value in settings.items():
        storage.write(key, value)
    storage.release()
    launch = ET.Element("launch")
    ET.SubElement(launch, "param", name="use_sim_time", value="true")
    include = ET.SubElement(launch, "include", file="$(find vins)/launch/x5.launch")
    ET.SubElement(include, "arg", name="config_file", value=str(output / "vins.yaml"))
    topics = ["/vins_estimator/odometry", "/vins_estimator/tag_odometry"]
    ET.SubElement(
        launch,
        "node",
        pkg="rosbag",
        type="record",
        name="trajectory_record",
        args=shlex.join(["-O", str(output / "results/odometry.bag"), *topics]),
    )
    ET.ElementTree(launch).write(output / "run.launch", encoding="unicode")
    (output / "replay.sh").write_text(
        "#!/usr/bin/env bash\nset -euo pipefail\n"
        'exec rosbag play --clock --delay 2 --rate "${REPLAY_RATE:-0.25}" '
        + shlex.join(bags)
        + "\n"
    )
    metadata = {
        "mode": mode,
        "input": str(directory),
        "input_sha256": hashes,
        "input_validation": validation,
        "offline_result": str(result) if result else None,
        "visual_initialization_sha256": prior_hashes,
        "prior_count": 0 if prior is None else len(prior),
        "gt_consumed": False,
        "export_topic": topics[1] if prior is not None else topics[0],
        "frame": f"tag{anchor}_map" if prior is not None else "world",
        "reference_point": "IMU/body",
        "time_offset_applied_to_bag_s": 0.0,
    }
    (output / "run.json").write_text(json.dumps(metadata, indent=2) + "\n")
    incomplete.unlink()
    return metadata


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument(
        "--offline-result",
        type=Path,
        help="Use this matching offline run's visual initialization as tag priors",
    )
    args = parser.parse_args()
    try:
        metadata = prepare(args.input, args.output, args.offline_result)
    except (OSError, ValueError, KeyError) as exc:
        parser.exit(1, f"Preparation failed: {exc}\n")
    print(json.dumps(metadata, indent=2))


if __name__ == "__main__":
    main()

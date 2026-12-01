#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""Export one VINS odometry topic without resampling or filling gaps."""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
from rosbags.rosbag1 import Reader
from rosbags.typesys import Stores, get_typestore


def export(bag_path, topic, output):
    output = Path(output)
    if output.exists():
        raise ValueError("Output already exists")
    store = get_typestore(Stores.ROS1_NOETIC)
    rows, frame, previous_stamp = [], None, None
    with Reader(Path(bag_path)) as bag:
        connections = [connection for connection in bag.connections if connection.topic == topic]
        if not connections or any(c.msgtype != "nav_msgs/msg/Odometry" for c in connections):
            raise ValueError(f"No nav_msgs/Odometry topic {topic} in {bag_path}")
        for connection, _, raw in bag.messages(connections=connections):
            message = store.deserialize_ros1(raw, connection.msgtype)
            current_frame = (message.header.frame_id, message.child_frame_id)
            if frame is not None and current_frame != frame:
                raise ValueError("Odometry coordinate frame changed during the recording")
            frame = current_frame
            stamp = message.header.stamp.sec * 10**9 + message.header.stamp.nanosec
            p, q = message.pose.pose.position, message.pose.pose.orientation
            row = np.array([stamp / 1e9, p.x, p.y, p.z, q.x, q.y, q.z, q.w])
            norm = np.linalg.norm(row[4:])
            if not np.isfinite(row).all() or abs(norm - 1) > 1e-3 or stamp <= 0:
                raise ValueError("Invalid odometry pose or timestamp")
            row[4:] /= norm
            if previous_stamp is not None and stamp <= previous_stamp:
                if stamp == previous_stamp and np.allclose(row, rows[-1], rtol=0, atol=1e-10):
                    continue
                raise ValueError("Odometry timestamp reset or conflicting duplicate pose")
            rows.append(row)
            previous_stamp = stamp
    if len(rows) < 2:
        raise ValueError("Fewer than two output poses; inspect VINS initialization and logs")
    poses = np.asarray(rows)
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open("x") as stream:
        np.savetxt(
            stream,
            poses,
            fmt="%.10f",
            header=(f"{topic}; T_{frame[0]}_body; seconds meters qx qy qz qw; no resampling"),
        )
    return {
        "output": str(output),
        "topic": topic,
        "frame_id": frame[0],
        "child_frame_id": frame[1],
        "poses": len(rows),
        "duration_s": float(poses[-1, 0] - poses[0, 0]),
        "sampling_hz": float((len(rows) - 1) / (poses[-1, 0] - poses[0, 0])),
        "maximum_gap_s": float(np.diff(poses[:, 0]).max()),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bag", required=True, type=Path)
    parser.add_argument(
        "--topic",
        required=True,
        choices=["/vins_estimator/odometry", "/vins_estimator/tag_odometry"],
    )
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    try:
        print(json.dumps(export(args.bag, args.topic, args.output), indent=2))
    except (OSError, ValueError) as exc:
        parser.exit(1, f"Export failed: {exc}\n")


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Zhang Junjie and MILD contributors.
"""Convert a raw X5 recording and its calibration into AprilVINS sensor input."""
import argparse
from bisect import bisect_left, bisect_right
import csv
import hashlib
import json
from pathlib import Path
import shutil
import subprocess

from check_recording import check_recording
from input_format import (FORMAT, FRAME_FIELDS, IMAGE_TOPICS,
                          IMU_FIELDS, IMU_TOPIC, calibration_files, calibration_info,
                          dependency_error, increasing, milliseconds_to_ns,
                          nanoseconds_to_ms, read_csv)


def index_frames(packets, frames, stream_bytes, limited=False):
    """Match decoded access-unit byte ranges to complete SDK callback ranges."""
    starts, ends, clocks = [], [], []
    offset = 0
    for row in packets:
        size = int(row["size"])
        if size <= 0:
            raise ValueError("Invalid SDK packet size")
        starts.append(offset)
        offset += size
        ends.append(offset)
        clocks.append(milliseconds_to_ns(row["sdk_timestamp"]))
    if offset != stream_bytes:
        raise ValueError("Video bytes do not match packet metadata")
    indexed, used = [], set()
    for index, frame in enumerate(frames):
        if frame.get("pict_type") not in ("I", "P"):
            raise ValueError("Reordered/B-frame video is not supported by this packet-clock converter")
        begin, size = int(frame["pkt_pos"]), int(frame["pkt_size"])
        end = begin + size
        first, last = bisect_left(starts, begin), bisect_left(ends, end)
        if (first >= len(starts) or last >= len(ends) or starts[first] != begin or
                ends[last] != end or first > last):
            raise ValueError("Frame %d cannot be matched to complete SDK packets; timestamps would be ambiguous" % index)
        selected = set(range(first, last + 1))
        stamps = {clocks[i] for i in selected if clocks[i] > 0}
        if used.intersection(selected) or len(stamps) != 1:
            raise ValueError("Frame %d has ambiguous SDK timestamps" % index)
        used.update(selected)
        indexed.append({"frame_index": index, "sdk_ns": stamps.pop(),
                        "packet_index": first, "packet_count": last - first + 1,
                        "byte_offset": begin, "byte_size": size,
                        "width": int(frame["width"]), "height": int(frame["height"])})
    increasing([row["sdk_ns"] for row in indexed], "Video")
    if not limited and any(clocks[i] > 0 and i not in used for i in range(len(packets))):
        raise ValueError("Some timed SDK packets produced no decoded frame")
    return indexed


def probe_frames(path, maximum):
    command = ["ffprobe", "-v", "error", "-select_streams", "v:0"]
    if maximum:
        command += ["-read_intervals", "%%+#%d" % maximum]
    command += ["-show_frames", "-show_entries", "frame=pkt_pos,pkt_size,pict_type,width,height",
                "-of", "json", str(path)]
    print("Inspecting encoded frame boundaries...", flush=True)
    result = subprocess.run(command, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    if result.returncode or result.stderr.strip():
        raise ValueError("Video inspection reported a decoding error: " + result.stderr.strip()[-1000:])
    return json.loads(result.stdout)["frames"]


def write_csv(path, fields, rows):
    with path.open("x", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def write_bag(path, video, frames, imu, origin_ns, size):
    import cv2
    import numpy as np
    from rosbags.rosbag1 import Writer
    from rosbags.typesys import Stores, get_typestore

    store = get_typestore(Stores.ROS1_NOETIC)
    types = store.types
    time_type, header_type = types["builtin_interfaces/msg/Time"], types["std_msgs/msg/Header"]
    image_type, imu_type = types["sensor_msgs/msg/CompressedImage"], types["sensor_msgs/msg/Imu"]
    vector, quaternion = types["geometry_msgs/msg/Vector3"], types["geometry_msgs/msg/Quaternion"]

    def header(stamp, frame_id, seq):
        sec, ns = divmod(stamp, 1000000000)
        return header_type(seq, time_type(sec, ns), frame_id)

    def write_imu(bag, connection, index):
        sample = imu[index]
        stamp = sample["sdk_ns"] - origin_ns + 1000000000
        covariance = np.zeros(9, dtype=np.float64)
        covariance[0] = -1
        message = imu_type(header(stamp, "imu0", index), quaternion(0., 0., 0., 1.), covariance,
                           vector(*sample["gyro"]), np.zeros(9), vector(*sample["acc"]), np.zeros(9))
        bag.write(connection, stamp, store.serialize_ros1(message, message.__msgtype__))

    capture = cv2.VideoCapture(str(video))
    if not capture.isOpened():
        raise ValueError("Cannot decode " + str(video))
    decoded = imu_index = 0
    try:
        with Writer(path) as bag:
            image_connections = [bag.add_connection(topic, image_type.__msgtype__, typestore=store) for topic in IMAGE_TOPICS]
            imu_connection = bag.add_connection(IMU_TOPIC, imu_type.__msgtype__, typestore=store)
            for index, frame in enumerate(frames):
                while decoded <= frame["frame_index"]:
                    ok, image = capture.read()
                    if not ok:
                        raise ValueError("Video ended before its indexed frames")
                    decoded += 1
                if image.shape[:2] != (size[1], size[0] * 2):
                    raise ValueError("Decoded dimensions differ from calibration")
                stamp = frame["sdk_ns"] - origin_ns + 1000000000
                while imu_index < len(imu) and imu[imu_index]["sdk_ns"] <= frame["sdk_ns"]:
                    write_imu(bag, imu_connection, imu_index)
                    imu_index += 1
                gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
                for camera, connection in enumerate(image_connections):
                    half = gray[:, camera * size[0]:(camera + 1) * size[0]]
                    ok, encoded = cv2.imencode(".png", half, [cv2.IMWRITE_PNG_COMPRESSION, 1])
                    if not ok:
                        raise ValueError("PNG encoding failed")
                    message = image_type(header(stamp, "cam%d" % camera, index), "mono8; png compressed", encoded.reshape(-1))
                    bag.write(connection, stamp, store.serialize_ros1(message, message.__msgtype__))
                if (index + 1) % 100 == 0:
                    print("Wrote %d/%d stereo pairs" % (index + 1, len(frames)), flush=True)
            while imu_index < len(imu):
                write_imu(bag, imu_connection, imu_index)
                imu_index += 1
    finally:
        capture.release()


def prepare(recording, calibration, output, maximum=0):
    import numpy as np

    recording, calibration, output = map(lambda p: Path(p).resolve(), (recording, calibration, output))
    if output.exists():
        raise ValueError("Output must be a new directory: " + str(output))
    if maximum < 0:
        raise ValueError("--max-frames must be nonnegative")
    raw = check_recording(recording)
    if not raw["ok"]:
        raise ValueError("Raw recording check failed: " + "; ".join(raw["errors"]))
    if set(raw["streams"]) != {"0"}:
        raise ValueError("Expected one side-by-side dual-fisheye stream with index 0")
    session = (recording / "session.txt").read_text()
    if not all(value in session.splitlines() for value in ("sensor: all", "stitch: 0")):
        raise ValueError("Record with both sensors and in-camera stitching disabled")
    video = recording / raw["streams"]["0"]["file"]
    packets = read_csv(recording / "video_packets.csv")
    frames = index_frames(packets, probe_frames(video, maximum), video.stat().st_size, bool(maximum))
    if any(frame["width"] != 2 * frame["height"] for frame in frames):
        raise ValueError("Expected two square fisheye views arranged side by side")
    size = (frames[0]["width"] // 2, frames[0]["height"])
    if any((f["width"] // 2, f["height"]) != size for f in frames):
        raise ValueError("Image dimensions changed within the recording")
    info = calibration_info(calibration, size)
    files = calibration_files(calibration)
    imu = [{"sdk_ns": milliseconds_to_ns(row["timestamp"]),
            "gyro": [float(row[k]) for k in ("gx", "gy", "gz")],
            "acc": [float(row[k]) * 9.80665 for k in ("ax", "ay", "az")]}
           for row in read_csv(recording / "imu.csv")]
    imu_times = [sample["sdk_ns"] for sample in imu]
    increasing(imu_times, "IMU")
    if not np.isfinite([s["gyro"] + s["acc"] for s in imu]).all():
        raise ValueError("Non-finite converted IMU values")
    before = len(frames)
    td_ns = round(info["td_s"] * 1000000000)
    frames = [f for f in frames
              if imu_times[0] <= min(f["sdk_ns"], f["sdk_ns"] + td_ns)
              and max(f["sdk_ns"], f["sdk_ns"] + td_ns) <= imu_times[-1]]
    if len(frames) < 2:
        raise ValueError("Need at least two stereo frames bracketed by IMU samples")
    first_needed = frames[0]["sdk_ns"] + min(0, td_ns)
    last_needed = frames[-1]["sdk_ns"] + max(0, td_ns)
    start = max(0, bisect_right(imu_times, first_needed - 500000000) - 1)
    end = min(len(imu), bisect_left(imu_times, last_needed + 500000000) + 1)
    imu = imu[start:end]
    origin_ns = min(frames[0]["sdk_ns"], imu[0]["sdk_ns"])
    output.mkdir(parents=True, exist_ok=False)
    try:
        (output / "calibration").mkdir()
        for name in files:
            shutil.copyfile(calibration / name, output / "calibration" / name)
        (output / "raw_metadata").mkdir()
        for name in ("session.txt", "preview_param.txt", "video_packets.csv", "exposure.csv", "imu.csv"):
            shutil.copyfile(recording / name, output / "raw_metadata" / name)
        write_bag(output / "sensors.bag", video, frames, imu, origin_ns, size)
        frame_rows = [{**{key: frame[key] for key in FRAME_FIELDS if key not in ("timestamp_ns", "sdk_timestamp_ms")},
                       "timestamp_ns": frame["sdk_ns"] - origin_ns + 1000000000,
                       "sdk_timestamp_ms": nanoseconds_to_ms(frame["sdk_ns"])} for frame in frames]
        write_csv(output / "frames.csv", FRAME_FIELDS, frame_rows)
        imu_rows = [{"timestamp_ns": s["sdk_ns"] - origin_ns + 1000000000,
                     **dict(zip(IMU_FIELDS[1:], s["gyro"] + s["acc"]))} for s in imu]
        write_csv(output / "imu.csv", IMU_FIELDS, imu_rows)
        manifest = {"format": FORMAT, "bag": "sensors.bag", "frames": "frames.csv", "imu": "imu.csv",
                    "calibration": {name: "calibration/" + name for name in files},
                    "image_topics": list(IMAGE_TOPICS), "imu_topic": IMU_TOPIC,
                    "image_width": size[0], "image_height": size[1], "image_encoding": "mono8; png compressed",
                    "stereo_frames": len(frames), "imu_samples": len(imu),
                    "tag_family": "tagCustom48h12", "tag_size_m": 0.108,
                    "time": {"unit": "ns", "sdk_origin_ns": origin_ns, "start_offset_ns": 1000000000,
                             "image_source": "SDK video packet timestamp, matched by decoded frame byte ranges",
                             "imu_source": "SDK IMU timestamp", "td_s": info["td_s"], "td_applied": False},
                    "trimmed_unbracketed_frames": before - len(frames), "frame_limit": maximum or None,
                    "source_warnings": raw["warnings"],
                    "calibration_sha256": {name: hashlib.sha256((calibration / name).read_bytes()).hexdigest() for name in files}}
        (output / "input.json").write_text(json.dumps(manifest, indent=2) + "\n")
        from check_input import check_input
        check_input(output)
    except BaseException as error:
        (output / "INCOMPLETE.txt").write_text("Preparation did not finish: " + str(error) + "\n")
        raise
    print("Prepared %d stereo pairs and %d IMU samples: %s" % (len(frames), len(imu), output), flush=True)
    return manifest


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path)
    parser.add_argument("--calibration-dir", type=Path, required=True,
                        help="Directory containing cam0.yaml, cam1.yaml and camera_imu.yaml")
    parser.add_argument("--out", type=Path, required=True, help="New output directory")
    parser.add_argument("--max-frames", type=int, default=0,
                        help="Prepare at most the first N frames for a quick check (0: full recording)")
    args = parser.parse_args()
    try:
        prepare(args.recording, args.calibration_dir, args.out, args.max_frames)
    except ImportError as error:
        parser.exit(1, dependency_error(error) + "\n")
    except Exception as error:
        parser.exit(1, "Preparation failed: " + str(error) + "\n")


if __name__ == "__main__":
    main()

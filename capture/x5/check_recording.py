#!/usr/bin/env python3
"""Check raw X5 recording structure without changing the recording."""
# SPDX-License-Identifier: GPL-3.0-only
# Copyright (c) 2026 Zhang Junjie and MILD contributors.
import argparse
import csv
from decimal import Decimal, InvalidOperation
import json
from pathlib import Path
import shutil
import subprocess
import sys


SCHEMAS = {
    "imu.csv": ["timestamp", "ax", "ay", "az", "gx", "gy", "gz", "host_time_ns"],
    "exposure.csv": ["timestamp", "exposure_time", "host_time_ns"],
    "video_packets.csv": ["sdk_timestamp", "stream_type", "stream_index", "size", "host_time_ns"],
}


def read_metadata(path):
    result = {}
    with path.open(encoding="utf-8") as stream:
        for line in stream:
            if ":" in line:
                key, value = line.split(":", 1)
                result[key.strip()] = value.strip()
    return result


def check_recording(directory, probe_video=False):
    root = Path(directory).resolve()
    errors, warnings = [], []
    report = {
        "scope": "Raw recording integrity; calibration and localization accuracy are not checked.",
        "directory": str(root), "tables": {}, "streams": {},
        "errors": errors, "warnings": warnings,
    }
    packet_bytes = {}
    for name, fields in SCHEMAS.items():
        summary = {"rows": 0, "invalid_rows": 0, "decreasing_timestamps": 0,
                   "repeated_timestamps": 0}
        previous = {}
        try:
            with (root / name).open(newline="", encoding="utf-8") as stream:
                reader = csv.DictReader(stream)
                if reader.fieldnames != fields:
                    errors.append(name + ": unexpected CSV columns")
                    continue
                for row in reader:
                    summary["rows"] += 1
                    try:
                        if None in row or any(row[key] is None for key in fields):
                            raise ValueError("missing or extra fields")
                        values = {key: Decimal(row[key]) for key in fields}
                        if not all(value.is_finite() for value in values.values()):
                            raise ValueError("non-finite value")
                        host = int(row["host_time_ns"])
                        if host <= 0:
                            raise ValueError("invalid host timestamp")
                        packet = name == "video_packets.csv"
                        timestamp = values["sdk_timestamp" if packet else "timestamp"]
                        if timestamp < 0:
                            raise ValueError("negative SDK timestamp")
                        index = int(row["stream_index"]) if packet else 0
                        if packet:
                            size, stream_type = int(row["size"]), int(row["stream_type"])
                            if index < 0 or size <= 0 or not 0 <= stream_type <= 255:
                                raise ValueError("invalid video packet")
                            packet_bytes[index] = packet_bytes.get(index, 0) + size
                        if name == "exposure.csv" and values["exposure_time"] < 0:
                            raise ValueError("negative exposure time")
                        if index in previous:
                            summary["decreasing_timestamps"] += int(timestamp < previous[index])
                            summary["repeated_timestamps"] += int(timestamp == previous[index])
                        previous[index] = timestamp
                        summary.setdefault("first_sdk_timestamp", str(timestamp))
                        summary["last_sdk_timestamp"] = str(timestamp)
                        summary.setdefault("first_host_time_ns", host)
                        summary["last_host_time_ns"] = host
                    except (ValueError, InvalidOperation, KeyError):
                        summary["invalid_rows"] += 1
        except (OSError, UnicodeError, csv.Error) as error:
            errors.append(name + ": " + str(error))
        report["tables"][name] = summary
        if not summary["rows"]:
            errors.append(name + ": no data rows")
        if summary["invalid_rows"]:
            errors.append(name + ": invalid numeric or CSV rows")
        if summary["decreasing_timestamps"]:
            errors.append(name + ": SDK timestamps go backwards within a stream")
        if summary["repeated_timestamps"] and name != "video_packets.csv":
            warnings.append(name + ": repeated SDK timestamps; inspect clock precision before alignment")

    files = list(root.glob("stream_*.h264")) + list(root.glob("stream_*.h265"))
    for index, expected in packet_bytes.items():
        candidates = [p for p in files if p.stem == "stream_" + str(index)]
        if len(candidates) != 1:
            errors.append("stream_%d: expected exactly one h264 or h265 file" % index)
            continue
        path = candidates[0]
        try:
            actual = path.stat().st_size
        except OSError as error:
            errors.append(path.name + ": " + str(error))
            continue
        info = {"file": path.name, "bytes": actual, "packet_bytes": expected}
        report["streams"][str(index)] = info
        if actual != expected:
            errors.append(path.name + ": file size differs from summed packet sizes")
        if probe_video:
            try:
                if not shutil.which("ffprobe"):
                    raise ValueError("ffprobe is required for --probe-video")
                proc = subprocess.run(
                    ["ffprobe", "-v", "error", "-select_streams", "v:0", "-show_entries",
                     "stream=codec_name,width,height", "-of", "json", str(path)],
                    stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, timeout=30, check=True)
                video = json.loads(proc.stdout)["streams"][0]
                if video.get("width", 0) <= 0 or video.get("height", 0) <= 0:
                    raise ValueError("invalid decoded dimensions")
                expected_codec = "h264" if path.suffix == ".h264" else "hevc"
                if video.get("codec_name") != expected_codec:
                    raise ValueError("codec does not match stream extension")
                info["video"] = video
                if proc.stderr.strip():
                    warnings.append(path.name + ": ffprobe reported decoder warnings")
            except (OSError, ValueError, KeyError, IndexError, subprocess.SubprocessError) as error:
                errors.append(path.name + ": video probe failed: " + str(error))
    if not packet_bytes:
        errors.append("No usable video packets")
    known = {"stream_" + str(index) for index in packet_bytes}
    for path in files:
        if path.stem not in known:
            errors.append(path.name + ": no matching packet rows")

    metadata = {}
    for name in ("session.txt", "preview_param.txt"):
        try:
            metadata[name] = read_metadata(root / name)
            if not metadata[name]:
                errors.append(name + ": empty metadata")
        except (OSError, UnicodeError) as error:
            errors.append(name + ": " + str(error))
    session = metadata.get("session.txt", {})
    if session.get("format_version") == "2":
        if session.get("capture_complete") != "1":
            errors.append("session.txt: recording did not finish successfully")
        expected_counts = {
            "video_packets": report["tables"].get("video_packets.csv", {}).get("rows", 0),
            "video_bytes": sum(packet_bytes.values()),
            "imu_samples": report["tables"].get("imu.csv", {}).get("rows", 0),
            "exposure_samples": report["tables"].get("exposure.csv", {}).get("rows", 0),
        }
        for key, count in expected_counts.items():
            if session.get(key) != str(count):
                errors.append("session.txt: " + key + " does not match recorded data")
    try:
        start = int(session["started_host_time_ns"])
        end = int(session["ended_host_time_ns"])
        if end <= start:
            raise ValueError("end is not after start")
        report["session_duration_s"] = (end - start) / 1e9
    except (KeyError, ValueError):
        errors.append("session.txt: missing or invalid start/end timestamps")
    report["ok"] = not errors
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path)
    parser.add_argument("--probe-video", action="store_true", help="Also inspect each video with ffprobe")
    parser.add_argument("--json", type=Path, help="Write a new report file; an existing file is not overwritten")
    args = parser.parse_args(argv)
    report = check_recording(args.recording, args.probe_video)
    rendered = json.dumps(report, indent=2) + "\n"
    if args.json:
        try:
            with args.json.open("x", encoding="utf-8") as output:
                output.write(rendered)
        except OSError as error:
            parser.error("Could not save report: " + str(error))
    print(rendered, end="")
    return 0 if report["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())

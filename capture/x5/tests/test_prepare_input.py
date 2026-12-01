#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Zhang Junjie and MILD contributors.
"""Offline conversion tests using a synthetic dual-view H.264 recording."""
import copy
import csv
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest

import cv2
import numpy as np
from rosbags.rosbag1 import Reader
from rosbags.typesys import Stores, get_typestore

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from check_input import check_input
from input_format import IMAGE_TOPICS, IMU_TOPIC
from prepare_input import index_frames, prepare, probe_frames


def write_table(path, fields, rows):
    with path.open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(fields)
        writer.writerows(rows)


def make_calibration(path, td=-0.01):
    path.mkdir(exist_ok=True)
    for camera in (0, 1):
        content = "%YAML:1.0\n---\nmodel_type: POLYFISHEYE\nimage_width: 32\nimage_height: 32\nprojection_parameters:\n"
        for key in ("k2", "k3", "k4", "k5", "k6", "k7", "p1", "p2", "A11", "A12", "A22", "u0", "v0"):
            content += "  %s: %s\n" % (key, 16. if key in ("A11", "A22", "u0", "v0") else 0.)
        (path / ("cam%d.yaml" % camera)).write_text(content)
    storage = cv2.FileStorage(str(path / "camera_imu.yaml"), cv2.FILE_STORAGE_WRITE)
    storage.write("body_T_cam0", np.eye(4))
    storage.write("body_T_cam1", np.eye(4))
    storage.write("td", td)
    storage.release()


class PreparationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory(prefix="mild-input-test-")
        cls.addClassCleanup(cls.temp.cleanup)
        cls.root = Path(cls.temp.name)
        cls.raw = cls.root / "recording"
        cls.raw.mkdir()
        cls.calibration = cls.root / "calibration"
        make_calibration(cls.calibration)
        # The 66 ms interval deliberately represents a missing video frame.
        cls.stamps = [1000.125, 1033.125, 1066.125, 1132.125, 1165.125, 1198.125, 1231.125, 1264.125]
        images = np.empty((8, 32, 64), dtype=np.uint8)
        for index, image in enumerate(images):
            image[:, :32] = 20 + index
            image[:, 32:] = 200 + index
        video = cls.raw / "stream_0.h264"
        subprocess.run(["ffmpeg", "-v", "error", "-f", "rawvideo", "-pix_fmt", "gray",
                        "-video_size", "64x32", "-framerate", "30", "-i", "pipe:0",
                        "-c:v", "libx264", "-preset", "ultrafast", "-qp", "0", "-bf", "0",
                        "-pix_fmt", "yuv420p", str(video)], input=images.tobytes(), check=True)
        cls.frames = probe_frames(video, 0)
        assert len(cls.frames) == len(cls.stamps)
        packets = [(stamp, 1, 0, frame["pkt_size"], 1000000000 + index)
                   for index, (stamp, frame) in enumerate(zip(cls.stamps, cls.frames))]
        write_table(cls.raw / "video_packets.csv", ["sdk_timestamp", "stream_type", "stream_index", "size", "host_time_ns"], packets)
        imu = [(stamp + 0.125, 0.1, -0.2, 1., 0.01, -0.02, 0.03, 1000000000 + stamp)
               for stamp in range(985, 1286, 5)]
        write_table(cls.raw / "imu.csv", ["timestamp", "ax", "ay", "az", "gx", "gy", "gz", "host_time_ns"], imu)
        write_table(cls.raw / "exposure.csv", ["timestamp", "exposure_time", "host_time_ns"],
                    [(stamp, 0.002, 1000000000 + i) for i, stamp in enumerate(cls.stamps)])
        (cls.raw / "session.txt").write_text(
            "format_version: 2\nsensor: all\nstitch: 0\ncapture_complete: 1\n"
            "started_host_time_ns: 1000000000\nended_host_time_ns: 2000000000\n"
            "video_packets: 8\nvideo_bytes: %d\nimu_samples: %d\nexposure_samples: 8\n" % (video.stat().st_size, len(imu)))
        (cls.raw / "preview_param.txt").write_text("camera_name: Synthetic test\nencode_type: h264\n")
        cls.prepared = cls.root / "prepared"
        cls.manifest = prepare(cls.raw, cls.calibration, cls.prepared)

    def test_bag_preserves_clock_gap_units_and_camera_order(self):
        report = check_input(self.prepared)
        self.assertEqual(report["stereo_frames"], 8)
        self.assertFalse(self.manifest["time"]["td_applied"])
        store = get_typestore(Stores.ROS1_NOETIC)
        times = {topic: [] for topic in IMAGE_TOPICS}
        with Reader(self.prepared / "sensors.bag") as bag:
            for connection, stamp, data in bag.messages():
                message = store.deserialize_ros1(data, connection.msgtype)
                if connection.topic == IMU_TOPIC:
                    self.assertAlmostEqual(message.linear_acceleration.z, 9.80665)
                    self.assertAlmostEqual(message.linear_acceleration.y, -0.2 * 9.80665)
                    self.assertAlmostEqual(message.angular_velocity.x, 0.01)
                else:
                    index = len(times[connection.topic])
                    times[connection.topic].append(stamp)
                    decoded = cv2.imdecode(message.data, cv2.IMREAD_UNCHANGED)
                    expected = (20 if connection.topic == IMAGE_TOPICS[0] else 200) + index
                    self.assertLessEqual(abs(float(decoded.mean()) - expected), 1.)
        self.assertEqual(times[IMAGE_TOPICS[0]], times[IMAGE_TOPICS[1]])
        self.assertEqual(np.diff(times[IMAGE_TOPICS[0]]).tolist(), [33000000, 33000000, 66000000, 33000000, 33000000, 33000000, 33000000])
        self.assertEqual(times[IMAGE_TOPICS[0]][0], 1015000000)
        with (self.prepared / "frames.csv").open() as stream:
            self.assertEqual(next(csv.DictReader(stream))["sdk_timestamp_ms"], "1000.125")

    def test_refuses_existing_output(self):
        before = (self.prepared / "input.json").read_bytes()
        with self.assertRaisesRegex(ValueError, "new directory"):
            prepare(self.raw, self.calibration, self.prepared)
        self.assertEqual(before, (self.prepared / "input.json").read_bytes())

    def test_h265_without_reordered_frames(self):
        encoders = subprocess.run(["ffmpeg", "-hide_banner", "-encoders"],
                                  stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, check=True)
        if "libx265" not in encoders.stdout:
            self.skipTest("This FFmpeg build has no libx265 encoder for the synthetic fixture")
        raw = self.root / "hevc-recording"
        shutil.copytree(self.raw, raw)
        video = raw / "stream_0.h265"
        subprocess.run(["ffmpeg", "-v", "error", "-i", str(raw / "stream_0.h264"),
                        "-vsync", "0", "-c:v", "libx265", "-preset", "ultrafast", "-x265-params",
                        "lossless=1:bframes=0:pools=none:frame-threads=1:log-level=error", str(video)], check=True)
        (raw / "stream_0.h264").unlink()
        frames = probe_frames(video, 0)
        self.assertEqual(len(frames), len(self.stamps))
        write_table(raw / "video_packets.csv", ["sdk_timestamp", "stream_type", "stream_index", "size", "host_time_ns"],
                    [(stamp, 1, 0, frame["pkt_size"], 1000000000 + index)
                     for index, (stamp, frame) in enumerate(zip(self.stamps, frames))])
        session = (raw / "session.txt").read_text()
        session = session.replace("video_bytes: %d" % (self.raw / "stream_0.h264").stat().st_size,
                                  "video_bytes: %d" % video.stat().st_size)
        (raw / "session.txt").write_text(session)
        (raw / "preview_param.txt").write_text("camera_name: Synthetic test\nencode_type: h265\n")
        manifest = prepare(raw, self.calibration, self.root / "hevc-prepared")
        self.assertEqual(manifest["stereo_frames"], 8)

    def test_trims_images_without_imu_after_calibrated_time_shift(self):
        calibration = self.root / "shifted-calibration"
        make_calibration(calibration, td=-0.05)
        manifest = prepare(self.raw, calibration, self.root / "shifted")
        self.assertEqual(manifest["trimmed_unbracketed_frames"], 2)
        self.assertEqual(manifest["stereo_frames"], 6)

    def test_rejects_inconsistent_calibration(self):
        calibration = self.root / "wrong-calibration"
        shutil.copytree(self.calibration, calibration)
        path = calibration / "cam0.yaml"
        path.write_text(path.read_text().replace("image_width: 32", "image_width: 16"))
        output = self.root / "wrong-size"
        with self.assertRaisesRegex(ValueError, "dimensions"):
            prepare(self.raw, calibration, output)
        self.assertFalse(output.exists())

    def test_optional_imu_noise_is_preserved_and_validated(self):
        calibration = self.root / "noise-calibration"
        shutil.copytree(self.calibration, calibration)
        noise = calibration / "imu.yaml"
        noise.write_text("%YAML:1.0\n---\nimu_topic: /imu0\nupdate_rate_hz: 500.0\n"
                         "accelerometer_noise_density: 0.001\naccelerometer_random_walk: 0.0001\n"
                         "gyroscope_noise_density: 0.0002\ngyroscope_random_walk: 0.00002\n")
        output = self.root / "with-noise"
        manifest = prepare(self.raw, calibration, output)
        self.assertEqual(manifest["calibration"]["imu.yaml"], "calibration/imu.yaml")
        self.assertEqual(noise.read_bytes(), (output / "calibration/imu.yaml").read_bytes())
        noise.write_text(noise.read_text().replace("update_rate_hz: 500.0", "update_rate_hz: -1.0"))
        with self.assertRaisesRegex(ValueError, "update_rate_hz"):
            prepare(self.raw, calibration, self.root / "bad-noise")

    def test_split_callback_timing_must_be_unambiguous(self):
        frame = {"pkt_pos": 0, "pkt_size": 30, "pict_type": "I", "width": 64, "height": 32}
        packets = [{"size": 10, "sdk_timestamp": 1000}, {"size": 20, "sdk_timestamp": 1000}]
        self.assertEqual(index_frames(packets, [frame], 30)[0]["packet_count"], 2)
        packets[1]["sdk_timestamp"] = 1033
        with self.assertRaisesRegex(ValueError, "ambiguous"):
            index_frames(packets, [frame], 30)
        frame["pict_type"] = "B"
        with self.assertRaisesRegex(ValueError, "Reordered"):
            index_frames(packets, [frame], 30)

    def test_checker_detects_changed_calibration_imu_and_clock(self):
        output = self.root / "tampered"
        shutil.copytree(self.prepared, output)
        for filename, replacement, expected_error in [
            ("calibration/cam0.yaml", lambda text: text + "\n# changed\n", "Calibration changed"),
            ("imu.csv", lambda text: text.replace("0.01,", "0.99,", 1), "IMU values differ"),
            ("frames.csv", lambda text: text.replace("1000.125", "1000.126", 1), "SDK clock")]:
            path = output / filename
            original = path.read_text()
            path.write_text(replacement(original))
            with self.assertRaisesRegex(ValueError, expected_error):
                check_input(output)
            path.write_text(original)
        original = copy.deepcopy(self.manifest)
        original["time"]["td_applied"] = True
        (output / "input.json").write_text(json.dumps(original))
        with self.assertRaisesRegex(ValueError, "applied twice"):
            check_input(output)


if __name__ == "__main__":
    unittest.main()

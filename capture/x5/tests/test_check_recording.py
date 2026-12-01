# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Zhang Junjie and MILD contributors.
"""Synthetic raw-recording integrity cases; no camera data are bundled."""
import importlib.util
from pathlib import Path
import tempfile
import unittest

spec = importlib.util.spec_from_file_location("check_recording", Path(__file__).resolve().parents[1] / "check_recording.py")
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class RecordingChecks(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.root = Path(self.temp.name)
        self.addCleanup(self.temp.cleanup)
        self.write("imu.csv", "timestamp,ax,ay,az,gx,gy,gz,host_time_ns\n100,0,0,1,0,0,0,1000000001\n102,0,0,1,0,0,0,1002000001\n")
        self.write("exposure.csv", "timestamp,exposure_time,host_time_ns\n100.123456789,0.02,1000000001\n133.456789012,0.02,1033333334\n")
        self.write("video_packets.csv", "sdk_timestamp,stream_type,stream_index,size,host_time_ns\n100,32,0,3,1000000001\n133,32,0,3,1033333334\n")
        self.write("session.txt", "format_version: 2\nstarted_host_time_ns: 1000000000\nended_host_time_ns: 1100000000\ncapture_complete: 1\nvideo_packets: 2\nvideo_bytes: 6\nimu_samples: 2\nexposure_samples: 2\n")
        self.write("preview_param.txt", "camera_name: Synthetic test\nencode_type: h264\n")
        (self.root / "stream_0.h264").write_bytes(b"abcdef")

    def write(self, name, content):
        (self.root / name).write_text(content)

    def test_valid_structure(self):
        report = module.check_recording(self.root)
        self.assertTrue(report["ok"], report["errors"])
        self.assertEqual(report["streams"]["0"]["bytes"], 6)

    def test_truncated_video_fails(self):
        (self.root / "stream_0.h264").write_bytes(b"abc")
        self.assertFalse(module.check_recording(self.root)["ok"])

    def test_empty_imu_fails(self):
        self.write("imu.csv", "timestamp,ax,ay,az,gx,gy,gz,host_time_ns\n")
        self.assertFalse(module.check_recording(self.root)["ok"])

    def test_backwards_imu_fails(self):
        path = self.root / "imu.csv"
        self.write(path.name, path.read_text().replace("102,", "99,"))
        self.assertFalse(module.check_recording(self.root)["ok"])

    def test_invalid_number_fails(self):
        path = self.root / "imu.csv"
        self.write(path.name, path.read_text().replace("102,0,", "102,NaN,"))
        self.assertFalse(module.check_recording(self.root)["ok"])

    def test_packet_timestamp_repeats_are_allowed(self):
        path = self.root / "video_packets.csv"
        self.write(path.name, path.read_text().replace("133,", "100,"))
        self.assertTrue(module.check_recording(self.root)["ok"])

    def test_legacy_exposure_quantization_warns(self):
        path = self.root / "exposure.csv"
        self.write(path.name, path.read_text().replace("133.456789012", "100.123456789"))
        report = module.check_recording(self.root)
        self.assertTrue(report["ok"])
        self.assertTrue(report["warnings"])

    def test_unclean_stop_fails(self):
        path = self.root / "session.txt"
        self.write(path.name, path.read_text().replace("capture_complete: 1", "capture_complete: 0"))
        self.assertFalse(module.check_recording(self.root)["ok"])

    def test_incorrect_session_counts_fail(self):
        path = self.root / "session.txt"
        self.write(path.name, path.read_text().replace("imu_samples: 2", "imu_samples: 3"))
        self.assertFalse(module.check_recording(self.root)["ok"])

    def test_missing_preview_metadata_fails(self):
        (self.root / "preview_param.txt").unlink()
        self.assertFalse(module.check_recording(self.root)["ok"])

    def test_extra_stream_fails(self):
        (self.root / "stream_1.h264").write_bytes(b"unindexed")
        self.assertFalse(module.check_recording(self.root)["ok"])

    def test_invalid_columns_fails(self):
        self.write("imu.csv", "wrong,header\n1,2\n")
        self.assertFalse(module.check_recording(self.root)["ok"])

    def test_no_overwrite_of_report(self):
        path = self.root / "report.json"
        path.write_text("existing")
        with self.assertRaises(SystemExit):
            module.main([str(self.root), "--json", str(path)])
        self.assertEqual(path.read_text(), "existing")


if __name__ == "__main__":
    unittest.main()

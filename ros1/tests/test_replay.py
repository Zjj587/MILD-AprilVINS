# SPDX-License-Identifier: GPL-3.0-only
"""Check clock, frame, quaternion, and failure behavior of the ROS replay bridge."""
import importlib.util
from pathlib import Path
import tempfile
import unittest

import numpy as np
from rosbags.rosbag1 import Reader
from rosbags.typesys import Stores, get_typestore


def load(name):
    spec = importlib.util.spec_from_file_location(
        name, Path(__file__).resolve().parents[1] / f"{name}.py"
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


prepare = load("prepare_run")
exporter = load("export_tum")


class ReplayTests(unittest.TestCase):
    def test_prior_clock_covariance_and_tum_roundtrip(self):
        poses = np.array([[1.234567891, 1, 2, 3, 0, 0, 0, 1], [1.334567891, 4, 5, 6, 0, 0, 1, 0]])
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            bag = root / "prior.bag"
            prepare.write_prior_bag(bag, poses, "tag3_map")
            store = get_typestore(Stores.ROS1_NOETIC)
            with Reader(bag) as reader:
                connection, stamp, raw = next(reader.messages())
                message = store.deserialize_ros1(raw, connection.msgtype)
                self.assertEqual(stamp, 1233567891)
                self.assertEqual(message.header.stamp.nanosec, 234567891)
                self.assertEqual(message.header.frame_id, "tag3_map")
                self.assertEqual(message.child_frame_id, "body")
                self.assertAlmostEqual(message.pose.covariance[0], 0.01**2)
                self.assertAlmostEqual(message.pose.covariance[21], np.deg2rad(3) ** 2)
            info = exporter.export(bag, "/tag_pose_prior", root / "poses.tum")
            np.testing.assert_allclose(np.loadtxt(root / "poses.tum"), poses, rtol=0, atol=1e-10)
            self.assertEqual(info["poses"], 2)
            with self.assertRaisesRegex(ValueError, "already exists"):
                exporter.export(bag, "/tag_pose_prior", root / "poses.tum")
            with self.assertRaisesRegex(ValueError, "No nav_msgs"):
                exporter.export(bag, "/missing", root / "missing.tum")

    def test_conflicting_duplicate_rejected(self):
        poses = np.array([[1, 0, 0, 0, 0, 0, 0, 1], [1, 1, 0, 0, 0, 0, 0, 1]])
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            prepare.write_prior_bag(root / "duplicate.bag", poses, "map")
            with self.assertRaisesRegex(ValueError, "conflicting duplicate"):
                exporter.export(root / "duplicate.bag", "/tag_pose_prior", root / "poses.tum")
            self.assertFalse((root / "poses.tum").exists())

    def test_invalid_quaternion_rejected(self):
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp) / "bad.tum"
            np.savetxt(path, [[1, 0, 0, 0, 0, 0, 0, 0], [2, 0, 0, 0, 0, 0, 0, 0]])
            with self.assertRaisesRegex(ValueError, "Non-unit"):
                prepare.read_poses(path)


if __name__ == "__main__":
    unittest.main()

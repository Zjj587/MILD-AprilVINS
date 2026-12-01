# SPDX-License-Identifier: GPL-3.0-only
"""Geometry, IMU and convergence checks using analytical or constructed data."""
import ctypes as C
import json
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from aprilvins import camera_model as model
from aprilvins.detector import ImageU8, TagDetector
from aprilvins.initialize import pnp
from aprilvins.input import load_imu
from aprilvins.joint_estimator import preintegrate, interp_reference
from aprilvins.pipeline import export_anchor_frame, run_stages


ROOT = Path(__file__).resolve().parents[2]


class InputTests(unittest.TestCase):
    def test_exact_50ms_imu_gap_is_accepted(self):
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp) / "imu.csv"
            path.write_text(
                "timestamp_ns,wx,wy,wz,ax,ay,az\n"
                "5000000000,0,0,0,0,0,9.80665\n"
                "5050000000,0,0,0,0,0,9.80665\n"
            )
            imu, max_gap = load_imu(path)
            self.assertEqual(max_gap, 0.05)
            np.testing.assert_allclose(imu["t"], [5.0, 5.05], atol=1e-12)
            np.testing.assert_allclose(imu["acc"][:, 2], 9.80665)

    def test_imu_gaps_above_50ms_report_the_interval(self):
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp) / "imu.csv"
            for gap_ns in (50_000_001, 98_000_000):
                with self.subTest(gap_ns=gap_ns):
                    path.write_text(
                        "timestamp_ns,wx,wy,wz,ax,ay,az\n"
                        "5000000000,0,0,0,0,0,9.80665\n"
                        f"{5000000000 + gap_ns},0,0,0,0,0,9.80665\n"
                    )
                    with self.assertRaisesRegex(ValueError, "input time 5.000000000.*exceeds 0.05 s"):
                        load_imu(path)


class GeometryTests(unittest.TestCase):
    def test_calibration_comments_and_flow_mapping_preserve_camera_model(self):
        path = ROOT / "capture/x5/calibration/x5_1920/cam0.yaml"
        reference = model.parse_poly_yaml(path)
        source = path.read_text()
        prefix, projection = source.split("projection_parameters:\n", 1)
        entries = [line.strip() for line in projection.splitlines() if line.strip()]
        commented = prefix + "projection_parameters:\n" + "\n".join(
            "   " + entry + " # calibration coefficient" for entry in entries
        ) + "\n"
        flow = prefix + "projection_parameters: { " + ", ".join(entries) + " }\n"
        with tempfile.TemporaryDirectory() as temp:
            for name, text in (("commented", commented), ("flow", flow)):
                with self.subTest(format=name):
                    candidate = Path(temp) / f"{name}.yaml"
                    candidate.write_text(text)
                    self.assertEqual(model.parse_poly_yaml(candidate), reference)

    def test_missing_projection_parameter_is_not_silently_zero(self):
        source = (ROOT / "capture/x5/calibration/x5_1920/cam0.yaml").read_text()
        incomplete = "\n".join(line for line in source.splitlines() if not line.strip().startswith("k2:"))
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp) / "incomplete.yaml"
            path.write_text(incomplete + "\n")
            with self.assertRaisesRegex(ValueError, "projection parameter k2"):
                model.parse_poly_yaml(path)

    def test_fisheye_lift_project_and_square_pose(self):
        camera = model.parse_poly_yaml(ROOT / "capture/x5/calibration/x5_1920/cam0.yaml")
        corners = model.marker_corners(0.108)
        rotation = Rotation.from_euler("xyz", [0.3, -0.2, 0.1]).as_matrix()
        translation = np.array([0.2, 0.15, 0.8])
        points = corners @ rotation.T + translation
        pixels = camera.project(points)
        rays = camera.lift(pixels)
        np.testing.assert_allclose(
            rays, points / np.linalg.norm(points, axis=1)[:, None], atol=1e-9
        )
        pose, error = pnp(camera, pixels, corners, model)
        self.assertLess(error, 1e-7)
        np.testing.assert_allclose(pose[:3, :3], rotation, atol=1e-7)
        np.testing.assert_allclose(pose[:3, 3], translation, atol=1e-7)

    def test_static_imu_integration_and_constant_rotation(self):
        times = np.linspace(0, 1, 501)
        imu = {"t": times, "gyro": np.zeros((501, 3)), "acc": np.tile([0, 0, 9.80665], (501, 1))}
        start, end = np.array([0.0, 0.5]), np.array([0.2, 0.8])
        rotation, velocity, position = preintegrate(imu, start, end)
        dt = end - start
        np.testing.assert_allclose(rotation, np.tile(np.eye(3), (2, 1, 1)), atol=1e-12)
        np.testing.assert_allclose(velocity, dt[:, None] * [0, 0, 9.80665], atol=1e-12)
        np.testing.assert_allclose(position, 0.5 * dt[:, None] ** 2 * [0, 0, 9.80665], atol=1e-12)
        imu["gyro"][:, 2] = 0.4
        rotation, _, _ = preintegrate(imu, start, end)
        np.testing.assert_allclose(
            Rotation.from_matrix(rotation).as_rotvec(), dt[:, None] * [0, 0, 0.4], atol=1e-12
        )

    def test_visual_prior_does_not_bridge_long_gaps(self):
        trajectory = np.array(
            [[1.0, 0, 0, 0, 0, 0, 0, 1], [1.02, 0, 0, 0, 0, 0, 0, 1], [2.0, 0, 0, 0, 0, 0, 0, 1]]
        )
        _, _, supported = interp_reference(
            trajectory, np.array([1.0, 1.01, 1.03, 2.0, 2.1]), np.zeros(3)
        )
        np.testing.assert_array_equal(supported, [True, True, False, True, False])

    def test_output_is_body_pose_in_refined_anchor_frame(self):
        with tempfile.TemporaryDirectory() as temp:
            stage = Path(temp)
            anchor = model.transform_from_params(np.array([0.2, -0.1, 0.3, 1.0, 2.0, 3.0]))
            local_positions = np.array([[0.2, 0.1, 0.7], [0.3, 0.15, 0.8]])
            local_rotation = Rotation.from_euler("xyz", [0.1, 0.2, -0.1])
            world_positions = local_positions @ anchor[:3, :3].T + anchor[:3, 3]
            world_rotation = Rotation.from_matrix(anchor[:3, :3]) * local_rotation
            poses = np.column_stack(
                [[1.0, 1.1], world_positions, np.tile(world_rotation.as_quat(), (2, 1))]
            )
            np.savetxt(stage / "trajectory.tum", poses)
            x = np.r_[np.zeros(18), model.params_from_transform(anchor), np.zeros(9)]
            np.savez(stage / "optimized_state.npz", node_t=[1.0, 1.1], tags=[3], x=x)
            result, tag_map = export_anchor_frame(stage, 3)
            np.testing.assert_allclose(result[:, 1:4], local_positions, atol=1e-12)
            np.testing.assert_allclose(
                result[:, 4:], np.tile(local_rotation.as_quat(), (2, 1)), atol=1e-12
            )
            np.testing.assert_allclose(tag_map["3"], np.eye(4), atol=1e-12)


class ConvergenceTests(unittest.TestCase):
    def fake_solver(self, successes):
        def solve(entry, sensor, policy, out, resume):
            success = successes.pop(0)
            (out / "generation_summary.json").write_text(
                json.dumps(
                    {
                        "optimizer_success": success,
                        "nfev": 1,
                        "elapsed_s": 0.01,
                        "message": "constructed test",
                    }
                )
            )
            np.savetxt(
                out / "trajectory.tum", [[1, 0, 0, 0, 0, 0, 0, 1], [1.1, 0, 0, 0, 0, 0, 0, 1]]
            )
            np.savez(out / "initial_maps.npz", tags=[0], maps=np.zeros((1, 6)))
            np.savez(out / "optimized_state.npz", x=np.zeros(33), node_t=[1.0, 1.1], tags=[0])

        return solve

    def test_nonconverged_second_stage_preserves_first(self):
        with tempfile.TemporaryDirectory() as temp, patch(
            "aprilvins.pipeline.joint_estimator.solve", side_effect=self.fake_solver([True, False])
        ) as solve:
            selected, records = run_stages({}, {"camera_imu_td_s": -0.008}, Path(temp) / "stages")
            self.assertEqual(selected.name, "stage1")
            self.assertEqual(solve.call_count, 2)
            self.assertFalse(records[-1]["converged"])

    def test_nonconverged_first_stage_fails(self):
        with tempfile.TemporaryDirectory() as temp, patch(
            "aprilvins.pipeline.joint_estimator.solve", side_effect=self.fake_solver([False])
        ) as solve:
            with self.assertRaisesRegex(ValueError, "first optimization stage"):
                run_stages({}, {"camera_imu_td_s": -0.008}, Path(temp) / "stages")
            self.assertEqual(solve.call_count, 1)


class DetectorTests(unittest.TestCase):
    def test_custom48h12_decodes_known_id_and_rejects_blank(self):
        library = Path(
            os.environ.get("APRILVINS_TEST_LIBRARY", ROOT / "build/apriltag/libapriltag.so")
        )
        if not library.is_file():
            self.skipTest("Build the bundled AprilTag library or set APRILVINS_TEST_LIBRARY")
        detector = TagDetector(library, threads=1)
        lib = detector.lib
        lib.apriltag_to_image.argtypes = [C.c_void_p, C.c_int]
        lib.apriltag_to_image.restype = C.POINTER(ImageU8)
        lib.image_u8_destroy.argtypes = [C.POINTER(ImageU8)]
        lib.image_u8_destroy.restype = None
        rendered = lib.apriltag_to_image(detector.family, 3)
        try:
            im = rendered.contents
            tag = np.ctypeslib.as_array(im.buf, shape=(im.height, im.stride))[:, : im.width].copy()
        finally:
            lib.image_u8_destroy(rendered)
        canvas = cv2.resize(
            np.pad(tag, 2, constant_values=255), (600, 600), interpolation=cv2.INTER_NEAREST
        )
        try:
            detections = detector.detect(canvas)
            self.assertEqual([(row[0], row[1]) for row in detections], [(3, 0)])
            self.assertEqual(detections[0][2].shape, (4, 2))
            self.assertEqual(detector.detect(np.full((600, 600), 255, dtype=np.uint8)), [])
        finally:
            detector.close()


if __name__ == "__main__":
    unittest.main()

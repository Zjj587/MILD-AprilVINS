# SPDX-License-Identifier: GPL-3.0-only
# Copyright (c) 2026 Zhang Junjie and MILD contributors.
"""Local X5 input -> automatic visual initialization -> staged joint estimation."""
from contextlib import redirect_stdout
import hashlib
import json
from pathlib import Path
import platform
import shutil
import time

import cv2
import numpy as np
import scipy
from scipy.spatial.transform import Rotation

from . import __version__, camera_model, joint_estimator
from .initialize import initialize
from .input import extract

PACKAGE = Path(__file__).resolve().parent
POLICIES = ("policy_joint_v1.json", "policy_joint_converged.json", "policy_tighter_imu.json")


def sha(path):
    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for block in iter(lambda: stream.read(8 * 1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def write_json(path, value):
    path.write_text(json.dumps(value, indent=2, allow_nan=False) + "\n")


def read_trajectory(path):
    poses = np.loadtxt(path, ndmin=2)
    if poses.ndim != 2 or poses.shape[1] != 8 or len(poses) < 2 or not np.isfinite(poses).all():
        raise ValueError("Estimator produced an invalid TUM trajectory")
    if np.any(np.diff(poses[:, 0]) <= 0):
        raise ValueError("Estimator produced non-increasing timestamps")
    if not np.allclose(np.linalg.norm(poses[:, 4:], axis=1), 1, atol=1e-6):
        raise ValueError("Estimator produced invalid unit quaternions")
    return poses


def run_stages(entry, sensor, output):
    """Keep the last converged stage; a nonconverged first stage is a failure."""
    output.mkdir()
    previous, records = None, []
    for index, name in enumerate(POLICIES, 1):
        policy = json.loads((PACKAGE / "config" / name).read_text())
        # The time offset is applied only by the IMU preintegration queries.
        policy["imu_td_s"] = sensor["camera_imu_td_s"]
        stage = output / f"stage{index}"
        stage.mkdir()
        write_json(stage / "policy.json", policy)
        if previous is not None:
            shutil.copyfile(previous / "initial_maps.npz", stage / "initial_maps.npz")
        print(f"Optimizing stage {index}/{len(POLICIES)}...", flush=True)
        with (stage / "solver.log").open("w") as log, redirect_stdout(log):
            joint_estimator.solve(
                entry, sensor, policy, stage, previous / "optimized_state.npz" if previous else None
            )
        summary = json.loads((stage / "generation_summary.json").read_text())
        record = {
            "stage": index,
            "converged": summary["optimizer_success"],
            "nfev": summary["nfev"],
            "elapsed_s": summary["elapsed_s"],
            "message": summary["message"],
        }
        records.append(record)
        if not record["converged"]:
            if previous is None:
                raise ValueError(
                    "The first optimization stage did not converge; see work/stages/stage1/solver.log"
                )
            print(
                f"Stage {index} did not converge; retaining converged stage {index - 1}.",
                flush=True,
            )
            break
        read_trajectory(stage / "trajectory.tum")
        with np.load(stage / "optimized_state.npz", allow_pickle=False) as state:
            if not np.isfinite(state["x"]).all():
                raise ValueError("Non-finite optimized state")
        previous = stage
        print(f"Stage {index} converged in {record['elapsed_s']:.1f} s.", flush=True)
    return previous, records


def export_anchor_frame(stage, anchor):
    """Express poses and the refined map in the final anchor tag's frame."""
    poses = read_trajectory(stage / "trajectory.tum")
    with np.load(stage / "optimized_state.npz", allow_pickle=False) as state:
        count = len(state["node_t"])
        tags = state["tags"].copy()
        params = state["x"][count * 9 : count * 9 + len(tags) * 6].reshape(-1, 6)
    maps = {int(tag): camera_model.transform_from_params(x) for tag, x in zip(tags, params)}
    transform = camera_model.inverse(maps[anchor])
    poses[:, 1:4] = poses[:, 1:4] @ transform[:3, :3].T + transform[:3, 3]
    poses[:, 4:] = (
        Rotation.from_matrix(transform[:3, :3]) * Rotation.from_quat(poses[:, 4:])
    ).as_quat()
    # q and -q encode the same rotation. Keep a continuous sign for consumers.
    for i in range(1, len(poses)):
        if np.dot(poses[i - 1, 4:], poses[i, 4:]) < 0:
            poses[i, 4:] *= -1
    tag_map = {str(tag): (transform @ matrix).tolist() for tag, matrix in maps.items()}
    return poses, tag_map


def run(directory, output, library, threads=4):
    started = time.monotonic()
    directory, output, library = (Path(p).resolve() for p in (directory, output, library))
    if not library.is_file():
        raise ValueError(
            "Build the bundled AprilTag detector first; library not found: " + str(library)
        )
    if threads < 1:
        raise ValueError("--threads must be positive")
    output.mkdir(parents=True, exist_ok=False)
    incomplete = output / "INCOMPLETE.txt"
    incomplete.write_text(
        "Processing has not completed. See failure.json and work/ for diagnostics.\n"
    )
    work = output / "work"
    work.mkdir()
    try:
        obs, manifest, extraction = extract(directory, work, library, threads)
        with (work / "initialization.log").open("w") as log, redirect_stdout(log):
            initialization = initialize(
                obs, directory / "calibration", work / "initialization", manifest["tag_size_m"]
            )
        print(
            f"Initialized {initialization['prior_poses']} visual poses; "
            f"anchor tag {initialization['anchor_tag_id']}.",
            flush=True,
        )
        sensor = {
            "marker_size_m": manifest["tag_size_m"],
            "camera_imu_td_s": manifest["time"]["td_s"],
            "body_output_translation_m": [0.0, 0.0, 0.0],
            "output_time_offset_s": 0.0,
            "extrinsics_yaml": str(directory / "calibration/camera_imu.yaml"),
            "cam0_yaml": str(directory / "calibration/cam0.yaml"),
            "cam1_yaml": str(directory / "calibration/cam1.yaml"),
        }
        entry = {
            "sequence_key": "recording",
            "observations": str(work / "observations.npz"),
            "imu": str(work / "imu.npz"),
            "reference": str(work / "initialization/tag_prior.tum"),
            "baseline": str(work / "initialization/motion_seed.tum"),
        }
        write_json(work / "sensor.json", sensor)
        stage, stages = run_stages(entry, sensor, work / "stages")
        poses, tag_map = export_anchor_frame(stage, initialization["anchor_tag_id"])
        expected_times = np.linspace(
            obs["frame_t"][0], obs["frame_t"][-1], int(np.ceil(np.ptp(obs["frame_t"]) / 0.1)) + 1
        )
        if len(poses) != len(expected_times) or not np.allclose(
            poses[:, 0], expected_times, rtol=0, atol=1e-9
        ):
            raise ValueError("Estimator output does not cover the expected camera time grid")
        temporary = output / "trajectory.pending"
        np.savetxt(
            temporary,
            poses,
            fmt="%.12f",
            header="timestamp_s tx_m ty_m tz_m qx qy qz qw; T_anchor_tag_body",
        )
        read_trajectory(temporary)
        gaps = np.diff(poses[:, 0])
        files = [
            "input.json",
            "frames.csv",
            "imu.csv",
            "sensors.bag",
            *manifest["calibration"].values(),
        ]
        source_files = [*PACKAGE.glob("*.py"), *PACKAGE.glob("config/*.json")]
        helper_files = [
            "capture/x5/check_input.py",
            "capture/x5/input_format.py",
            "third_party/apriltag/SOURCE_SHA256.json",
            "aprilvins/requirements.txt",
        ]
        report = {
            "format": "aprilvins-result-v1",
            "version": __version__,
            "method": "offline staged joint tag-map, body-pose, velocity, bias and gravity estimation",
            "input_sha256": {name: sha(directory / name) for name in files},
            "source_sha256": {str(p.relative_to(PACKAGE)): sha(p) for p in sorted(source_files)},
            "helper_sha256": {name: sha(PACKAGE.parent / name) for name in helper_files},
            "detector_library_sha256": sha(library),
            "environment": {
                "python": platform.python_version(),
                "numpy": np.__version__,
                "scipy": scipy.__version__,
                "opencv": cv2.__version__,
            },
            "extraction": extraction,
            "initialization": initialization,
            "stages": stages,
            "selected_stage": int(stage.name[5:]),
            "solver": json.loads((stage / "generation_summary.json").read_text()),
            "pose": {
                "transform": "T_anchor_tag_body",
                "reference_point": "IMU/body origin",
                "anchor_tag_id": initialization["anchor_tag_id"],
                "translation_unit": "m",
                "quaternion_order": "qx qy qz qw",
            },
            "time": {
                **manifest["time"],
                "output_unit": "s",
                "output_time_offset_s": 0.0,
                "note": "input timestamp_ns / 1e9; device-relative, not Unix time",
            },
            "output": {
                "poses": len(poses),
                "duration_s": float(np.ptp(poses[:, 0])),
                "effective_sampling_hz": float(1 / np.mean(gaps)),
                "maximum_dt_s": float(gaps.max()),
                "camera_span_coverage": 1.0,
                "trajectory_sha256": sha(temporary),
            },
            "imu_weighting": "Fixed residual scales from stage policies; imu.yaml noise values are not used as preintegration covariance",
            "gt_consumed": False,
            "historical_trajectories_consumed": False,
            "elapsed_s": time.monotonic() - started,
        }
        write_json(
            output / "tag_map.json",
            {
                "anchor_tag_id": initialization["anchor_tag_id"],
                "transform": "T_anchor_tag_tag",
                "tags": tag_map,
            },
        )
        write_json(output / "report.json", report)
        temporary.rename(output / "trajectory.tum")
        incomplete.unlink()
        print(
            f"Saved {len(poses)} poses to {output / 'trajectory.tum'} "
            f"({report['elapsed_s']:.1f} s processing).",
            flush=True,
        )
        return report
    except (Exception, KeyboardInterrupt) as error:
        write_json(output / "failure.json", {"type": type(error).__name__, "message": str(error)})
        raise

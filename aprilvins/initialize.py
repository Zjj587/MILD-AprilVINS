# SPDX-License-Identifier: GPL-3.0-only
# Copyright (c) 2026 Zhang Junjie and MILD contributors.
"""Tag-only automatic map/pose initialization; never imports benchmark trajectories.

Lift fisheye corners onto a virtual pinhole plane, enumerate square-IPPE poses,
form a co-observation graph, refine a sparse visual bundle, and solve per-frame
body poses. These are estimates used by the subsequent joint inertial solver.
"""
from __future__ import annotations

from collections import defaultdict
import json
from pathlib import Path
import time

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.sparse import lil_matrix
from scipy.spatial.transform import Rotation, Slerp


from . import camera_model as model


def average(transforms):
    array = np.stack(transforms)
    center = np.median(array[:, :3, 3], axis=0)
    keep = np.argsort(np.linalg.norm(array[:, :3, 3] - center, axis=1))[
        : max(1, int(len(array) * 0.7))
    ]
    out = np.eye(4)
    out[:3, :3] = Rotation.from_matrix(array[keep, :3, :3]).mean().as_matrix()
    out[:3, 3] = np.median(array[keep, :3, 3], axis=0)
    return out


def pnp(camera, pixels, corners, model):
    rays = camera.lift(pixels)
    z = np.mean(rays, axis=0)
    z /= np.linalg.norm(z)
    up = np.array([0.0, 1.0, 0.0]) if abs(z[1]) < 0.9 else np.array([1.0, 0.0, 0.0])
    x = np.cross(up, z)
    x /= np.linalg.norm(x)
    virtual = np.column_stack([x, np.cross(z, x), z])
    directions = rays @ virtual
    if directions[:, 2].min() < 0.1:
        return None
    pixels_normalized = np.ascontiguousarray(directions[:, :2] / directions[:, 2:3])
    results = cv2.solvePnPGeneric(
        corners,
        pixels_normalized,
        np.eye(3),
        None,
        flags=cv2.SOLVEPNP_IPPE_SQUARE,
        reprojectionError=np.zeros((2, 1), dtype=np.float64),
    )
    candidates = []
    for rvec, tvec in zip(results[1], results[2]):
        pose = np.eye(4)
        pose[:3, :3] = virtual @ Rotation.from_rotvec(rvec.ravel()).as_matrix()
        pose[:3, 3] = virtual @ tvec.ravel()
        points = corners @ pose[:3, :3].T + pose[:3, 3]
        if np.any(np.einsum("ij,ij->i", points, rays) <= 0):
            continue
        error = float(np.sqrt(np.mean((camera.project(points) - pixels) ** 2)))
        if np.isfinite(error):
            candidates.append((pose, error))
    if not candidates:
        return None
    return min(candidates, key=lambda item: item[1])


def initialize(obs, calibration, output, size):
    started = time.monotonic()
    output.mkdir(parents=True, exist_ok=False)
    cams = [model.parse_poly_yaml(calibration / f"cam{i}.yaml") for i in (0, 1)]
    storage = cv2.FileStorage(str(calibration / "camera_imu.yaml"), cv2.FILE_STORAGE_READ)
    bc = np.stack([storage.getNode(f"body_T_cam{i}").mat() for i in (0, 1)])
    storage.release()
    corners = model.marker_corners(size)
    transforms = {}
    frames = defaultdict(list)
    support = defaultdict(int)
    for index in range(len(obs["frame"])):
        camera, tag, frame = (int(obs[k][index]) for k in ("camera", "tag", "frame"))
        solved = pnp(cams[camera], obs["pixels"][index], corners, model)
        if solved is None or solved[1] > 3.0:
            continue
        transforms[index] = (bc[camera] @ solved[0], solved[1])
        frames[frame].append(index)
        support[tag] += 1
    if not support:
        raise ValueError("No geometrically usable tag observations")
    anchor = max(sorted(support), key=lambda key: support[key])
    pairs = defaultdict(list)
    for indices in frames.values():
        best = {}
        for index in indices:
            tag = int(obs["tag"][index])
            if tag not in best or transforms[index][1] < transforms[best[tag]][1]:
                best[tag] = index
        tags = sorted(best)
        for a, first in enumerate(tags):
            for second in tags[a + 1 :]:
                pairs[first, second].append(
                    model.inverse(transforms[best[first]][0]) @ transforms[best[second]][0]
                )
    edges = {key: average(value) for key, value in pairs.items() if len(value) >= 3}
    maps = {anchor: np.eye(4)}
    changed = True
    while changed:
        changed = False
        for (first, second), relative in sorted(
            edges.items(), key=lambda item: -len(pairs[item[0]])
        ):
            if first in maps and second not in maps:
                maps[second] = maps[first] @ relative
                changed = True
            elif second in maps and first not in maps:
                maps[first] = maps[second] @ model.inverse(relative)
                changed = True
    missing = set(np.unique(obs["tag"]).tolist()) - set(maps)
    if missing:
        raise ValueError(
            f"Tag map is disconnected or weakly observed: {sorted(missing)}. Record views with overlapping tags."
        )
    print(
        json.dumps(
            {
                "stage": "initializing_geometry",
                "anchor_tag": anchor,
                "tag_ids": sorted(maps),
                "usable_pnp": len(transforms),
            }
        ),
        flush=True,
    )

    # Uniform sampling is solely for visual initialization; the joint estimator
    # subsequently receives every decoded frame and every accepted detection.
    all_frames = sorted(frames)
    if len(all_frames) < 10:
        raise ValueError(
            "Fewer than 10 frames have usable tag geometry; record more clear views of fixed tags"
        )
    sampled = all_frames[::3]
    if sampled[-1] != all_frames[-1]:
        sampled.append(all_frames[-1])
    frame_index = {frame: i for i, frame in enumerate(sampled)}
    variable_tags = [tag for tag in sorted(maps) if tag != anchor]
    tag_index = {tag: i for i, tag in enumerate(variable_tags)}
    initial_poses = {}
    for frame in all_frames:
        initial_poses[frame] = average(
            [maps[int(obs["tag"][i])] @ model.inverse(transforms[i][0]) for i in frames[frame]]
        )
    x0 = np.concatenate(
        [
            *[model.params_from_transform(initial_poses[f]) for f in sampled],
            *[model.params_from_transform(maps[t]) for t in variable_tags],
        ]
    )
    use = np.array([i for f in sampled for i in frames[f]], dtype=int)
    fi = np.array([frame_index[int(f)] for f in obs["frame"][use]])
    ti = np.array([0 if int(t) == anchor else 1 + tag_index[int(t)] for t in obs["tag"][use]])
    cc = obs["camera"][use]
    count = len(sampled)

    def unpack(x):
        poses = x[: count * 6].reshape(-1, 6)
        tags = np.vstack([np.zeros(6), x[count * 6 :].reshape(-1, 6)])
        return poses, tags

    def residual(x):
        poses, tags = unpack(x)
        rotations = Rotation.from_rotvec(poses[:, :3]).as_matrix()
        tag_rotations = Rotation.from_rotvec(tags[:, :3]).as_matrix()
        world = np.einsum("nij,kj->nki", tag_rotations[ti], corners) + tags[ti, None, 3:]
        body = np.einsum("nji,nkj->nki", rotations[fi], world - poses[fi, None, 3:])
        camera_points = np.einsum("nji,nkj->nki", bc[cc, :3, :3], body - bc[cc, None, :3, 3])
        predicted = np.empty((len(use), 4, 2))
        for camera in (0, 1):
            mask = cc == camera
            predicted[mask] = (
                cams[camera].project(camera_points[mask].reshape(-1, 3)).reshape(-1, 4, 2)
            )
        return (predicted - obs["pixels"][use]).ravel()

    sparsity = lil_matrix((len(use) * 8, len(x0)), dtype=np.int8)
    for i in range(len(use)):
        sparsity[i * 8 : (i + 1) * 8, fi[i] * 6 : (fi[i] + 1) * 6] = 1
        if ti[i]:
            start = (count + ti[i] - 1) * 6
            sparsity[i * 8 : (i + 1) * 8, start : start + 6] = 1
    initial_rmse = float(np.sqrt(np.mean(residual(x0) ** 2)))
    fit = least_squares(
        residual,
        x0,
        jac_sparsity=sparsity.tocsr(),
        loss="soft_l1",
        f_scale=2.0,
        x_scale="jac",
        max_nfev=100,
    )
    if not np.isfinite(fit.x).all() or not np.isfinite(fit.fun).all():
        raise ValueError("Visual initialization produced non-finite geometry")
    fitted_poses, fitted_tags = unpack(fit.x)
    maps = {anchor: np.eye(4)}
    maps.update(
        {tag: model.transform_from_params(fitted_tags[1 + tag_index[tag]]) for tag in variable_tags}
    )
    sparse_times = obs["frame_t"][sampled]
    sparse_rotations = Slerp(sparse_times, Rotation.from_rotvec(fitted_poses[:, :3]))
    world_corners = {tag: corners @ pose[:3, :3].T + pose[:3, 3] for tag, pose in maps.items()}
    pose_rows, residuals, rejected = [], [], []
    all_observations = defaultdict(list)
    for index, frame in enumerate(obs["frame"]):
        all_observations[int(frame)].append(index)
    for frame in all_frames:
        stamp = obs["frame_t"][frame]
        seed = np.r_[
            sparse_rotations([stamp]).as_rotvec()[0],
            [np.interp(stamp, sparse_times, fitted_poses[:, j]) for j in (3, 4, 5)],
        ]
        indices = np.array(all_observations[frame], dtype=int)
        camera_ids = obs["camera"][indices]
        world = np.stack([world_corners[int(t)] for t in obs["tag"][indices]])

        def pose_residual(x):
            rotation = Rotation.from_rotvec(x[:3]).as_matrix()
            body = (world - x[3:]) @ rotation
            points = np.einsum(
                "nji,nkj->nki", bc[camera_ids, :3, :3], body - bc[camera_ids, None, :3, 3]
            )
            pixels = np.empty((len(indices), 4, 2))
            for camera in (0, 1):
                mask = camera_ids == camera
                pixels[mask] = cams[camera].project(points[mask].reshape(-1, 3)).reshape(-1, 4, 2)
            return (pixels - obs["pixels"][indices]).ravel()

        result = least_squares(pose_residual, seed, loss="soft_l1", f_scale=2.0, max_nfev=50)
        rmse = float(np.sqrt(np.mean(result.fun**2)))
        if not result.success or not np.all(np.isfinite(result.x)) or rmse > 4.0:
            rejected.append(frame)
            continue
        pose_rows.append(np.r_[stamp, result.x[3:], Rotation.from_rotvec(result.x[:3]).as_quat()])
        residuals.append(rmse)
    if len(pose_rows) < 10:
        raise ValueError("Insufficient reliable visual poses for inertial initialization")
    prior = np.asarray(pose_rows)
    times = obs["frame_t"]
    clipped = np.clip(times, prior[0, 0], prior[-1, 0])
    dense = np.column_stack(
        [
            times,
            *[np.interp(clipped, prior[:, 0], prior[:, j]) for j in (1, 2, 3)],
            Slerp(prior[:, 0], Rotation.from_quat(prior[:, 4:]))(clipped).as_quat(),
        ]
    )
    max_gap = float(np.diff(np.r_[times[0], prior[:, 0], times[-1]]).max())
    if max_gap > 3.0:
        raise ValueError(
            f"Usable tag geometry is required at least every 3 s; longest gap is {max_gap:.3f} s"
        )
    np.savetxt(
        output / "tag_prior.tum",
        prior,
        fmt="%.10f",
        header="Visual estimate from this raw recording; not GT. Local anchor-tag frame; IMU/body pose.",
    )
    np.savetxt(
        output / "motion_seed.tum",
        dense,
        fmt="%.10f",
        header="Interpolated visual initialization only; not a measured trajectory or final output.",
    )
    np.savez_compressed(
        output / "tag_map.npz",
        ids=np.array(sorted(maps)),
        poses=np.stack([maps[t] for t in sorted(maps)]),
    )
    diagnostics = {
        "method": "raw_tag_graph_visual_bundle_v1",
        "anchor_tag_id": anchor,
        "pnp_accepted": len(transforms),
        "total_observations": len(obs["frame"]),
        "pair_support": {f"{a}-{b}": len(v) for (a, b), v in pairs.items()},
        "visual_bundle_initial_rmse_px": initial_rmse,
        "visual_bundle_final_rmse_px": float(np.sqrt(np.mean(fit.fun**2))),
        "visual_bundle_converged": bool(fit.success),
        "visual_bundle_nfev": fit.nfev,
        "prior_poses": len(prior),
        "rejected_pose_frames": rejected,
        "prior_frame_fraction": len(prior) / len(times),
        "maximum_visual_gap_s": max_gap,
        "prior_reprojection_rmse_px_median": float(np.median(residuals)),
        "prior_reprojection_rmse_px_p95": float(np.percentile(residuals, 95)),
        "wall_s": time.monotonic() - started,
        "gt_consumed": False,
        "historical_trajectories_consumed": False,
        "accuracy_verified": False,
    }
    (output / "initialization.json").write_text(json.dumps(diagnostics, indent=2) + "\n")
    print(json.dumps({"stage": "initialized", **diagnostics}), flush=True)
    return diagnostics

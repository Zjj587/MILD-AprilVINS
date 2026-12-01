# SPDX-License-Identifier: GPL-3.0-only
# Copyright (c) 2026 Zhang Junjie and MILD contributors.
"""Offline tag-map/pose/velocity/bias estimator; no GT paths or imports.

Uses midpoint IMU preintegration with numerical first-order bias Jacobians.
Residual weights are explicit approximations, not a full
preintegrated covariance model. All observed IDs use identical code and policy.
"""
import hashlib
import json
from pathlib import Path
import time

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.sparse import lil_matrix
from scipy.spatial.transform import Rotation, Slerp

from . import camera_model as CAM


def hashfile(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def preintegrate(imu, start, end, bg=None, ba=None):
    bg = np.zeros(3) if bg is None else bg
    ba = np.zeros(3) if ba is None else ba
    duration = np.asarray(end) - np.asarray(start)
    steps = max(1, int(np.ceil(np.max(duration) / 0.003)))
    dt = duration / steps
    sample = start[:, None] + duration[:, None] * (np.arange(steps)[None, :] + 0.5) / steps
    gyro = (
        np.stack(
            [
                np.interp(sample.ravel(), imu["t"], imu["gyro"][:, j]).reshape(sample.shape)
                for j in range(3)
            ],
            axis=-1,
        )
        - bg
    )
    acc = (
        np.stack(
            [
                np.interp(sample.ravel(), imu["t"], imu["acc"][:, j]).reshape(sample.shape)
                for j in range(3)
            ],
            axis=-1,
        )
        - ba
    )
    rot = np.repeat(np.eye(3)[None], len(duration), axis=0)
    vel = np.zeros((len(duration), 3))
    pos = vel.copy()
    for k in range(steps):
        half = Rotation.from_rotvec(gyro[:, k] * dt[:, None] * 0.5).as_matrix()
        mid = rot @ half
        aw = np.einsum("nij,nj->ni", mid, acc[:, k])
        pos += vel * dt[:, None] + 0.5 * aw * dt[:, None] ** 2
        vel += aw * dt[:, None]
        rot = mid @ half
    return rot, vel, pos


def preintegrate_jacobians(imu, start, end):
    rot, vel, pos = preintegrate(imu, start, end)
    jr = np.zeros((len(start), 3, 3))
    jv = np.zeros((len(start), 3, 6))
    jp = jv.copy()
    eps = 1e-5
    for axis in range(6):
        bias = np.zeros(6)
        bias[axis] = eps
        r, v, p = preintegrate(imu, start, end, bias[:3], bias[3:])
        if axis < 3:
            jr[:, :, axis] = Rotation.from_matrix(np.swapaxes(rot, 1, 2) @ r).as_rotvec() / eps
        jv[:, :, axis] = (v - vel) / eps
        jp[:, :, axis] = (p - pos) / eps
    return {"r": rot, "v": vel, "p": pos, "jr": jr, "jv": jv, "jp": jp, "dt": end - start}


def corrected(pre, bias):
    r = pre["r"] @ Rotation.from_rotvec(np.einsum("nij,j->ni", pre["jr"], bias[:3])).as_matrix()
    v = pre["v"] + np.einsum("nij,j->ni", pre["jv"], bias)
    p = pre["p"] + np.einsum("nij,j->ni", pre["jp"], bias)
    return r, v, p


def interp_reference(traj, times, lever, maxgap=0.10):
    clipped = np.clip(times, traj[0, 0], traj[-1, 0])
    r = Slerp(traj[:, 0], Rotation.from_quat(traj[:, 4:8]))(clipped)
    p = np.column_stack([np.interp(clipped, traj[:, 0], traj[:, i]) for i in range(1, 4)])
    right = np.clip(np.searchsorted(traj[:, 0], times), 0, len(traj) - 1)
    left = np.maximum(right - 1, 0)
    supported = (times >= traj[0, 0]) & (times <= traj[-1, 0])
    supported &= (abs(traj[right, 0] - times) < 1e-7) | ((traj[right, 0] - traj[left, 0]) <= maxgap)
    return r.as_matrix(), p - r.apply(lever), supported


def init_maps(obs, frames_r, frames_p, supported, cams, bc, size, out):
    cache = out / "initial_maps.npz"
    tags = np.unique(obs["tag"])
    if cache.exists():
        data = np.load(cache)
        assert np.array_equal(data["tags"], tags)
        return data["maps"], tags
    maps = []
    corners = CAM.marker_corners(size)
    for tag in tags:
        candidates = np.flatnonzero(
            (obs["tag"] == tag) & supported[obs["frame"]] & (obs["hamming"] <= 1)
        )
        if len(candidates) < 3:
            raise ValueError("Insufficient reference support for observed tag " + str(tag))
        chosen = candidates[
            np.unique(np.linspace(0, len(candidates) - 1, min(7, len(candidates))).astype(int))
        ]
        transforms = []
        for index in chosen:
            c = int(obs["camera"][index])
            f = obs["frame"][index]
            ct, error, ok = CAM.solve_camera_tag_pose(
                cams[c],
                obs["pixels"][index],
                size,
                residual_mode="sphere",
                max_nfev=150,
                max_starts=4,
            )
            if not ok:
                continue
            wb = np.eye(4)
            wb[:3, :3] = frames_r[f]
            wb[:3, 3] = frames_p[f]
            transforms.append(wb @ bc[c] @ ct)
        if not transforms:
            raise ValueError("No initial tag pose " + str(tag))
        transforms = np.stack(transforms)
        med = np.median(transforms[:, :3, 3], axis=0)
        keep = np.argsort(np.linalg.norm(transforms[:, :3, 3] - med, axis=1))[
            : max(1, (len(transforms) + 1) // 2)
        ]
        initial = np.r_[
            Rotation.from_matrix(transforms[keep, :3, :3]).mean().as_rotvec(),
            np.median(transforms[keep, :3, 3], axis=0),
        ]
        # Fixed-reference fit is initialization only; map and poses are later optimized jointly.
        use = candidates[
            np.unique(np.linspace(0, len(candidates) - 1, min(300, len(candidates))).astype(int))
        ]
        ff = obs["frame"][use]
        cc = obs["camera"][use]

        def fun(x):
            world = Rotation.from_rotvec(x[:3]).apply(corners) + x[3:]
            body = np.einsum("nji,nkj->nki", frames_r[ff], world[None] - frames_p[ff, None])
            pc = np.einsum("nji,nkj->nki", bc[cc, :3, :3], body - bc[cc, None, :3, 3])
            pred = np.empty((len(use), 4, 2))
            for camera in (0, 1):
                mask = cc == camera
                pred[mask] = cams[camera].project(pc[mask].reshape(-1, 3)).reshape(-1, 4, 2)
            return np.nan_to_num(
                (pred - obs["pixels"][use]).ravel(), nan=1e3, posinf=1e3, neginf=-1e3
            )

        fit = least_squares(fun, initial, loss="soft_l1", f_scale=2.0, max_nfev=100, x_scale="jac")
        maps.append(fit.x)
        print(
            "initial map",
            int(tag),
            "fixed-reference pixel RMSE",
            round(np.sqrt(np.mean(fun(fit.x) ** 2)), 3),
            flush=True,
        )
    maps = np.asarray(maps)
    np.savez_compressed(cache, maps=maps, tags=tags)
    return maps, tags


def solve(entry, sensor, policy, out, resume=None):
    start_time = time.monotonic()
    out.mkdir(parents=True, exist_ok=True)
    generation_code_sha = hashfile(Path(__file__))
    obs = dict(np.load(entry["observations"]))
    imu = dict(np.load(entry["imu"]))
    baseline = np.loadtxt(entry["baseline"])
    reference = np.loadtxt(entry["reference"])
    ft = obs["frame_t"]
    duration = ft[-1] - ft[0]
    nt = np.linspace(ft[0], ft[-1], int(np.ceil(duration / policy["node_dt_s"])) + 1)
    n = len(nt)
    lever = np.array(sensor["body_output_translation_m"])
    offset = sensor["output_time_offset_s"]
    cams = {i: CAM.parse_poly_yaml(Path(sensor["cam" + str(i) + "_yaml"])) for i in (0, 1)}
    fs = cv2.FileStorage(sensor["extrinsics_yaml"], cv2.FILE_STORAGE_READ)
    bc = np.stack([fs.getNode("body_T_cam" + str(i)).mat() for i in (0, 1)])
    fs.release()
    frame_r, frame_p, supported = interp_reference(reference, ft + offset, lever)
    maps, tags = init_maps(obs, frame_r, frame_p, supported, cams, bc, sensor["marker_size_m"], out)
    keep = obs["hamming"] <= policy["max_hamming"]
    for key in ["frame", "camera", "tag", "hamming", "pixels"]:
        obs[key] = obs[key][keep]
    tagidx = np.searchsorted(tags, obs["tag"])
    camidx = obs["camera"]
    fi = obs["frame"]
    frame_node = np.clip(np.searchsorted(nt, ft, side="right") - 1, 0, n - 1)
    td = policy["imu_td_s"]
    integ = preintegrate_jacobians(imu, nt[frame_node] + td, ft + td)
    node_integ = preintegrate_jacobians(imu, nt[:-1] + td, nt[1:] + td)
    base_r, base_p, _ = interp_reference(baseline, nt + offset, lever)
    ref_r, ref_p, ref_support = interp_reference(reference, nt + offset, lever)
    ref_indices = np.flatnonzero(ref_support)
    velocity = np.gradient(base_p, nt, axis=0)
    state = np.column_stack([Rotation.from_matrix(base_r).as_rotvec(), base_p, velocity])
    acc = np.column_stack([np.interp(nt + td, imu["t"], imu["acc"][:, i]) for i in range(3)])
    gravity = -np.median(np.einsum("nij,nj->ni", base_r, acc), axis=0)
    gravity *= 9.80665 / max(np.linalg.norm(gravity), 1e-9)
    x0 = np.r_[state.ravel(), maps.ravel(), np.zeros(6), gravity]
    if resume is not None:
        saved = np.load(resume)
        assert np.array_equal(saved["node_t"], nt) and np.array_equal(saved["tags"], tags)
        assert saved["x"].shape == x0.shape
        x0 = saved["x"].copy()
    m = len(tags)
    globals_start = n * 9 + m * 6
    corners = CAM.marker_corners(sensor["marker_size_m"])
    dt = np.diff(nt)
    tau = integ["dt"]
    nobs = len(fi)
    ref_output = ref_p + np.einsum("nij,j->ni", ref_r, lever)

    def pieces(x):
        states = x[: n * 9].reshape(n, 9)
        mp = x[n * 9 : globals_start].reshape(m, 6)
        bias = x[globals_start : globals_start + 6]
        g = x[globals_start + 6 :]
        rr = Rotation.from_rotvec(states[:, :3]).as_matrix()
        pp = states[:, 3:6]
        vv = states[:, 6:9]
        dr, dv, dp = corrected(integ, bias)
        rf = rr[frame_node] @ dr
        pf = (
            pp[frame_node]
            + vv[frame_node] * tau[:, None]
            + 0.5 * g * tau[:, None] ** 2
            + np.einsum("nij,nj->ni", rr[frame_node], dp)
        )
        world = (
            np.einsum("nij,kj->nki", Rotation.from_rotvec(mp[:, :3]).as_matrix(), corners)
            + mp[:, None, 3:]
        )
        pb = np.einsum("nji,nkj->nki", rf[fi], world[tagidx] - pf[fi, None])
        pc = np.einsum("nji,nkj->nki", bc[camidx, :3, :3], pb - bc[camidx, None, :3, 3])
        pred = np.empty((nobs, 4, 2))
        for c in (0, 1):
            mask = camidx == c
            pred[mask] = cams[c].project(pc[mask].reshape(-1, 3)).reshape(-1, 4, 2)
        pixels = (pred - obs["pixels"]) / policy["corner_sigma_px"]
        nr, nv, np_ = corrected(node_integ, bias)
        er = (
            Rotation.from_matrix(
                np.swapaxes(nr, 1, 2) @ np.swapaxes(rr[:-1], 1, 2) @ rr[1:]
            ).as_rotvec()
            / policy["rotation_sigma_rad"]
        )
        ev = (np.einsum("nji,nj->ni", rr[:-1], vv[1:] - vv[:-1] - g * dt[:, None]) - nv) / policy[
            "velocity_sigma_mps"
        ]
        ep = (
            np.einsum(
                "nji,nj->ni",
                rr[:-1],
                pp[1:] - pp[:-1] - vv[:-1] * dt[:, None] - 0.5 * g * dt[:, None] ** 2,
            )
            - np_
        ) / policy["position_sigma_m"]
        op = pp[ref_indices] + np.einsum("nij,j->ni", rr[ref_indices], lever)
        rp = (op - ref_output[ref_indices]) / policy["reference_position_sigma_m"]
        rq = (
            Rotation.from_matrix(
                np.swapaxes(ref_r[ref_indices], 1, 2) @ rr[ref_indices]
            ).as_rotvec()
            / policy["reference_rotation_sigma_rad"]
        )
        bp = bias / np.array(
            [policy["gyro_bias_sigma_radps"]] * 3 + [policy["acc_bias_sigma_mps2"]] * 3
        )
        gn = np.array([(np.linalg.norm(g) - 9.80665) / policy["gravity_norm_sigma_mps2"]])
        gauge = (states[0, :6] - state[0, :6]) / policy.get("gauge_sigma", 1e6)
        return pixels, er, ev, ep, rp, rq, bp, gn, gauge

    def fun(x):
        return np.nan_to_num(
            np.concatenate([p.ravel() for p in pieces(x)]), nan=1e6, posinf=1e6, neginf=-1e6
        )

    nr = nobs * 8 + (n - 1) * 9 + len(ref_indices) * 6 + 13
    sparsity = lil_matrix((nr, len(x0)), dtype=np.int8)
    row = 0
    for o in range(nobs):
        node = frame_node[fi[o]]
        sparsity[row : row + 8, node * 9 : (node + 1) * 9] = 1
        sparsity[row : row + 8, n * 9 + tagidx[o] * 6 : n * 9 + (tagidx[o] + 1) * 6] = 1
        sparsity[row : row + 8, globals_start:] = 1
        row += 8
    for kind in range(3):
        for node in range(n - 1):
            sparsity[row : row + 3, node * 9 : (node + 2) * 9] = 1
            sparsity[row : row + 3, globals_start:] = 1
            row += 3
    for kind in range(2):
        for node in ref_indices:
            sparsity[row : row + 3, node * 9 : (node + 1) * 9] = 1
            row += 3
    sparsity[row : row + 7, globals_start:] = 1
    row += 7
    sparsity[row : row + 6, 0:6] = 1
    row += 6
    assert row == nr == len(fun(x0))
    print(
        "optimize",
        entry["sequence_key"],
        "nodes",
        n,
        "observations",
        nobs,
        "variables",
        len(x0),
        "residuals",
        nr,
        flush=True,
    )
    before = pieces(x0)
    opt = least_squares(
        fun,
        x0,
        jac_sparsity=sparsity.tocsr(),
        x_scale="jac",
        loss="soft_l1",
        f_scale=2.0,
        max_nfev=policy["max_nfev"],
        ftol=policy.get("ftol", 1e-5),
        xtol=1e-6,
        gtol=1e-5,
        tr_options={
            "atol": policy.get("linear_tol", 1e-5),
            "btol": policy.get("linear_tol", 1e-5),
            "maxiter": policy.get("linear_maxiter", 150),
        },
        verbose=1,
    )
    after = pieces(opt.x)
    states = opt.x[: n * 9].reshape(n, 9)
    rr = Rotation.from_rotvec(states[:, :3])
    output = np.column_stack([nt + offset, states[:, 3:6] + rr.apply(lever), rr.as_quat()])
    np.savetxt(out / "trajectory.tum", output, fmt="%.12f")
    np.savez_compressed(out / "optimized_state.npz", x=opt.x, node_t=nt, tags=tags)
    labels = [
        "corner",
        "rotation",
        "velocity",
        "position",
        "reference_position",
        "reference_rotation",
        "bias",
        "gravity",
        "gauge",
    ]
    stats = {
        "sequence_key": entry["sequence_key"],
        "optimizer_success": bool(opt.success),
        "message": opt.message,
        "nfev": opt.nfev,
        "cost": float(opt.cost),
        "optimality": float(opt.optimality),
        "output_rows": len(nt),
        "elapsed_s": time.monotonic() - start_time,
        "estimated_gyro_bias": opt.x[globals_start : globals_start + 3].tolist(),
        "estimated_acc_bias": opt.x[globals_start + 3 : globals_start + 6].tolist(),
        "estimated_gravity": opt.x[globals_start + 6 :].tolist(),
        "initial_normalized_rmse": {
            k: float(np.sqrt(np.mean(v**2))) if v.size else None for k, v in zip(labels, before)
        },
        "final_normalized_rmse": {
            k: float(np.sqrt(np.mean(v**2))) if v.size else None for k, v in zip(labels, after)
        },
        "trajectory_sha256": hashfile(out / "trajectory.tum"),
        "policy": policy,
        "source_sha256": generation_code_sha,
        "sensor_sha256": hashlib.sha256(json.dumps(sensor, sort_keys=True).encode()).hexdigest(),
        "sensor_config": sensor,
        "resume_state_sha256": hashfile(resume) if resume is not None else None,
    }
    (out / "generation_summary.json").write_text(json.dumps(stats, indent=2) + "\n")
    print(json.dumps(stats, indent=2), flush=True)

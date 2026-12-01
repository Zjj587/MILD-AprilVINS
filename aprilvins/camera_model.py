# SPDX-License-Identifier: GPL-3.0-only
# Copyright (c) 2026 Zhang Junjie and MILD contributors.
from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Literal, Tuple

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation


@dataclass
class PolyFisheye:
    name: str
    k2: float
    k3: float
    k4: float
    k5: float
    k6: float
    k7: float
    A11: float
    A12: float
    A22: float
    u0: float
    v0: float

    def project(self, pts_cam: np.ndarray) -> np.ndarray:
        pts = np.asarray(pts_cam, dtype=float)
        norms = np.linalg.norm(pts, axis=1)
        x = pts[:, 0] / norms
        y = pts[:, 1] / norms
        z = np.clip(pts[:, 2] / norms, -1.0, 1.0)
        theta = np.arccos(z)
        rho = np.hypot(x, y)
        cos_phi = np.ones_like(theta)
        sin_phi = np.zeros_like(theta)
        good = rho > 1e-12
        cos_phi[good] = x[good] / rho[good]
        sin_phi[good] = y[good] / rho[good]
        rr = (
            theta
            + self.k2 * theta**2
            + self.k3 * theta**3
            + self.k4 * theta**4
            + self.k5 * theta**5
            + self.k6 * theta**6
            + self.k7 * theta**7
        )
        pu0 = rr * cos_phi
        pu1 = rr * sin_phi
        u = self.A11 * pu0 + self.A12 * pu1 + self.u0
        v = self.A22 * pu1 + self.v0
        return np.column_stack([u, v])

    def lift(self, pixels: np.ndarray) -> np.ndarray:
        pts = np.asarray(pixels, dtype=float)
        pu1 = (pts[:, 1] - self.v0) / self.A22
        pu0 = (pts[:, 0] - self.u0 - self.A12 * pu1) / self.A11
        radius = np.hypot(pu0, pu1)
        theta = np.asarray(radius, dtype=float).copy()
        for _ in range(12):
            theta2 = theta * theta
            theta3 = theta2 * theta
            theta4 = theta3 * theta
            theta5 = theta4 * theta
            theta6 = theta5 * theta
            theta7 = theta6 * theta
            f = (
                theta
                + self.k2 * theta2
                + self.k3 * theta3
                + self.k4 * theta4
                + self.k5 * theta5
                + self.k6 * theta6
                + self.k7 * theta7
                - radius
            )
            df = (
                1.0
                + 2.0 * self.k2 * theta
                + 3.0 * self.k3 * theta2
                + 4.0 * self.k4 * theta3
                + 5.0 * self.k5 * theta4
                + 6.0 * self.k6 * theta5
                + 7.0 * self.k7 * theta6
            )
            theta -= f / np.where(np.abs(df) > 1e-12, df, 1.0)
        phi = np.arctan2(pu1, pu0)
        sin_theta = np.sin(theta)
        rays = np.column_stack(
            [
                sin_theta * np.cos(phi),
                sin_theta * np.sin(phi),
                np.cos(theta),
            ]
        )
        center = radius < 1e-12
        if np.any(center):
            rays[center] = np.asarray([0.0, 0.0, 1.0])
        return rays


def parse_poly_yaml(path: Path) -> PolyFisheye:
    lines = path.read_text(encoding="utf-8").splitlines()
    camera_name = path.stem
    pp: Dict[str, float] = {}
    in_projection = False
    for raw in lines:
        line = raw.strip()
        if not line or line.startswith("%") or line == "---":
            continue
        if line.startswith("camera_name:") and camera_name == path.stem:
            camera_name = line.split(":", 1)[1].strip()
        if line.startswith("projection_parameters:"):
            in_projection = True
            continue
        if in_projection:
            if raw and not raw.startswith((" ", "\t")):
                break
            if ":" in line:
                k, v = line.split(":", 1)
                try:
                    pp[k.strip()] = float(v.strip())
                except ValueError:
                    pass
    return PolyFisheye(
        name=camera_name,
        k2=float(pp["k2"]),
        k3=float(pp["k3"]),
        k4=float(pp["k4"]),
        k5=float(pp["k5"]),
        k6=float(pp["k6"]),
        k7=float(pp["k7"]),
        A11=float(pp["A11"]),
        A12=float(pp["A12"]),
        A22=float(pp["A22"]),
        u0=float(pp["u0"]),
        v0=float(pp["v0"]),
    )


def marker_corners(size_m: float) -> np.ndarray:
    s = size_m * 0.5
    return np.asarray([[-s, s, 0.0], [s, s, 0.0], [s, -s, 0.0], [-s, -s, 0.0]], dtype=float)


def transform_from_params(x: np.ndarray) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = Rotation.from_rotvec(x[:3]).as_matrix()
    T[:3, 3] = x[3:6]
    return T


def params_from_transform(T: np.ndarray) -> np.ndarray:
    return np.r_[Rotation.from_matrix(T[:3, :3]).as_rotvec(), T[:3, 3]]


def inverse(T: np.ndarray) -> np.ndarray:
    out = np.eye(4)
    out[:3, :3] = T[:3, :3].T
    out[:3, 3] = -out[:3, :3] @ T[:3, 3]
    return out


def solve_camera_tag_pose(
    cam: PolyFisheye,
    corners_px: np.ndarray,
    tag_size_m: float,
    max_nfev: int = 300,
    max_starts: int = 4,
    residual_mode: Literal["pixel", "sphere"] = "pixel",
) -> Tuple[np.ndarray, float, bool]:
    candidates = solve_camera_tag_pose_candidates(
        cam,
        corners_px,
        tag_size_m,
        max_nfev=max_nfev,
        max_starts=max_starts,
        residual_mode=residual_mode,
    )
    if not candidates:
        return np.eye(4), float("inf"), False
    best = min(candidates, key=lambda item: item[1])
    return best[0], best[1], best[2]


def solve_camera_tag_pose_candidates(
    cam: PolyFisheye,
    corners_px: np.ndarray,
    tag_size_m: float,
    max_nfev: int = 300,
    max_starts: int = 4,
    residual_mode: Literal["pixel", "sphere"] = "pixel",
) -> List[Tuple[np.ndarray, float, bool, int]]:
    obj = marker_corners(tag_size_m)
    c = np.asarray(corners_px, dtype=float)
    observed_rays = cam.lift(c)
    fx = (cam.A11 + cam.A22) * 0.5
    pix_w = max(np.linalg.norm(c[1] - c[0]), np.linalg.norm(c[2] - c[3]), 1.0)
    z0 = max(0.25, min(5.0, tag_size_m * fx / pix_w))
    x0 = np.zeros(6)
    x0[3:6] = [0.0, 0.0, z0]

    def residual(x: np.ndarray) -> np.ndarray:
        T = transform_from_params(x)
        pts_cam = (T[:3, :3] @ obj.T).T + T[:3, 3]
        if residual_mode == "sphere":
            norms = np.linalg.norm(pts_cam, axis=1)
            bad = norms < 1e-12
            pred_rays = pts_cam / np.where(bad[:, None], 1.0, norms[:, None])
            ray_error = pred_rays - observed_rays
            ray_error[bad] = 1e3
            return ray_error.ravel() * fx
        pred = cam.project(pts_cam)
        return (pred - c).ravel()

    starts = [
        x0,
        np.r_[math.pi, 0.0, 0.0, 0.0, 0.0, z0],
        np.r_[0.0, math.pi, 0.0, 0.0, 0.0, z0],
        np.r_[0.0, 0.0, math.pi, 0.0, 0.0, z0],
    ]
    max_starts = max(1, min(int(max_starts), len(starts)))
    max_nfev = max(1, int(max_nfev))
    candidates: List[Tuple[np.ndarray, float, bool, int]] = []
    for start_index, start in enumerate(starts[:max_starts]):
        try:
            result = least_squares(residual, start, max_nfev=max_nfev, loss="linear")
        except Exception:
            continue
        rmse = float(np.sqrt(np.mean(result.fun**2))) if result.fun.size else float("inf")
        T = transform_from_params(result.x)
        ok = bool(np.isfinite(rmse) and rmse < 6.0 and T[2, 3] > 0.05)
        candidates.append((T, rmse, ok, start_index))
    return candidates

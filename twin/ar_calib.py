"""Registration maths for the AR view (numpy only, so it can be tested without Kit).

Frames: `world` is the twin's stage (z up, metres). The headset reports points in its own tracking
space; the XR anchor is the transform from that space into the world. Both are gravity aligned, so
the anchor is a rotation about z plus a translation.
"""

from __future__ import annotations

import math

import numpy as np


def rot_z(yaw: float) -> np.ndarray:
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def transform(T: np.ndarray, points) -> np.ndarray:
    p = np.asarray(points, float)
    return p @ T[:3, :3].T + T[:3, 3]


def fit_yaw(measured, true) -> tuple[np.ndarray, np.ndarray]:
    """Least-squares rotation about z + translation taking `measured` onto `true` (N x 3, N >= 2).

    Returns (4x4 transform, per-point residual in metres).
    """
    m, w = np.asarray(measured, float), np.asarray(true, float)
    if m.shape != w.shape or m.ndim != 2 or m.shape[1] != 3 or len(m) < 2:
        raise ValueError("need N >= 2 matching 3D points")
    a, b = m - m.mean(0), w - w.mean(0)
    yaw = math.atan2(np.sum(a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]), np.sum(a[:, 0] * b[:, 0] + a[:, 1] * b[:, 1]))
    T = np.eye(4)
    T[:3, :3] = rot_z(yaw)
    T[:3, 3] = w.mean(0) - T[:3, :3] @ m.mean(0)
    return T, np.linalg.norm(transform(T, m) - w, axis=1)


def table_corners(table: dict) -> list[tuple[str, np.ndarray]]:
    """The robot table's top corners, named as seen from the robot (x forward, y left)."""
    cx, cy = table["position_xy"]
    hx, hy, z = table["size_x"] / 2.0, table["size_y"] / 2.0, table["height"]
    return [
        ("front-left corner", np.array([cx + hx, cy + hy, z])),
        ("front-right corner", np.array([cx + hx, cy - hy, z])),
        ("back-right corner", np.array([cx - hx, cy - hy, z])),
        ("back-left corner", np.array([cx - hx, cy + hy, z])),
    ]


def nudge(anchor: np.ndarray, move=(0.0, 0.0, 0.0), yaw: float = 0.0, pivot=(0.0, 0.0, 0.0)) -> np.ndarray:
    """Anchor after moving the whole virtual scene by `move` (world) and turning it by `yaw` about `pivot`.

    Moving the scene relative to the room is the inverse motion of the anchor.
    """
    p = np.asarray(pivot, float)
    S = np.eye(4)
    S[:3, :3] = rot_z(yaw)
    S[:3, 3] = p - S[:3, :3] @ p + np.asarray(move, float)
    return np.linalg.inv(S) @ anchor


def mean_rotation(Rs) -> np.ndarray:
    """The rotation closest to the average of several (3x3, N x 3 x 3)."""
    U, _, Vt = np.linalg.svd(np.mean(np.asarray(Rs, float), axis=0))
    R = U @ Vt
    if np.linalg.det(R) < 0:
        U[:, -1] *= -1
        R = U @ Vt
    return R


def fit_yaw_tip(positions, rotations, true, tip0, prior: float = 0.01, yaw: float | None = None):
    """Anchor and controller tip from touches with a controller: `positions` / `rotations` (N x 3,
    N x 3 x 3) are the controller's pose in tracking space, `true` the points it touched (world).

    Solves  true_i = Rz(yaw) (p_i + R_i tip) + d  for yaw, d and the tip (controller frame). The
    tip is pulled towards `tip0` with weight `prior` (m^2 per m^2), so it stays there when the
    touches do not tell it (the controller held the same way every time). Needs N >= 2. With `yaw`
    given, only the translation (and tip) are fitted: for touches that all sit at one point.

    Returns (4x4 anchor, tip, per-touch residual in metres).
    """
    p, R, w = np.asarray(positions, float), np.asarray(rotations, float), np.asarray(true, float)
    tip0 = np.asarray(tip0, float)
    n = len(p)
    if n < 2 or R.shape != (n, 3, 3) or w.shape != (n, 3):
        raise ValueError("need N >= 2 matching controller poses and points")
    k = math.sqrt(prior)

    def solve(yaw):
        Rz = rot_z(yaw)
        A = np.zeros((3 * n + 3, 6))
        b = np.zeros(3 * n + 3)
        for i in range(n):
            A[3 * i:3 * i + 3, :3] = Rz @ R[i]
            A[3 * i:3 * i + 3, 3:] = np.eye(3)
            b[3 * i:3 * i + 3] = w[i] - Rz @ p[i]
        A[3 * n:, :3] = k * np.eye(3)
        b[3 * n:] = k * tip0
        x = np.linalg.lstsq(A, b, rcond=None)[0]
        return float(np.sum((A @ x - b) ** 2)), x

    if yaw is None:
        yaws = np.radians(np.arange(0.0, 360.0, 1.0))
        best = min(yaws, key=lambda y: solve(y)[0])
        fine = best + np.radians(np.arange(-1.0, 1.0001, 0.01))
        yaw = min(fine, key=lambda y: solve(y)[0])
    _, x = solve(yaw)
    tip, d = x[:3], x[3:]
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = rot_z(yaw), d
    res = np.linalg.norm(np.einsum("ij,nj->ni", T[:3, :3], p + np.einsum("nij,j->ni", R, tip)) + d - w, axis=1)
    return T, tip, res

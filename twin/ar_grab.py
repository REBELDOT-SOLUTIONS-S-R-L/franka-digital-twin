"""Grab the twin's scene objects (/World/objects) in the headset.

Pinch inside an object (or press a controller's grip button) to pick it up: it follows the hand's
position and rotation until you let go. Pinch the held object with the other hand too and pull the
hands apart or together to scale it (uniformly, 1 cm to 1 m); turning the hands about each other
turns it. Movable objects are kinematic while held, so they do not fall out of the hand.
"""

from __future__ import annotations

import numpy as np
from pxr import Gf, UsdGeom, UsdPhysics

ROOT = "/World/objects"
REACH = 0.02             # m of slack around an object for a pinch to catch it
SIZE_MIN, SIZE_MAX = 0.01, 1.0


def quat_to_R(w, x, y, z) -> np.ndarray:
    n = np.sqrt(w * w + x * x + y * y + z * z) or 1.0
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def R_to_quat(R: np.ndarray) -> tuple[float, float, float, float]:
    t = np.trace(R)
    if t > 0:
        s = 2 * np.sqrt(t + 1)
        q = (0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s)
    else:
        i = int(np.argmax(np.diag(R)))
        j, k = (i + 1) % 3, (i + 2) % 3
        s = 2 * np.sqrt(max(1 + R[i, i] - R[j, j] - R[k, k], 1e-12))
        v = [0.0, 0.0, 0.0]
        v[i] = 0.25 * s
        v[j] = (R[j, i] + R[i, j]) / s
        v[k] = (R[k, i] + R[i, k]) / s
        q = ((R[k, j] - R[j, k]) / s, *v)
    return tuple(float(c) for c in q)


def rot_between(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Smallest rotation taking direction a onto direction b."""
    a, b = a / np.linalg.norm(a), b / np.linalg.norm(b)
    v, c = np.cross(a, b), float(np.dot(a, b))
    if c < -0.999999:  # opposite: turn half way round any perpendicular axis
        p = np.cross(a, [1.0, 0.0, 0.0])
        p = p if np.linalg.norm(p) > 1e-6 else np.cross(a, [0.0, 1.0, 0.0])
        p /= np.linalg.norm(p)
        return 2 * np.outer(p, p) - np.eye(3)
    K = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + K + K @ K / (1 + c)


class Grabber:
    def __init__(self, stage):
        self.stage = stage
        self.held = {}     # side -> (path, object pose in the hand's frame)
        self.last = None   # the object grabbed last (the panel's "Delete last")
        self.two = None    # (path, centre0, span0, R0, t0, scale0) while both hands hold one object
        self._was = {}     # side -> grabbing last frame

    # ------------------------------------------------------------------ object pose
    def _ops(self, prim):
        ops = {op.GetOpType(): op for op in UsdGeom.Xformable(prim).GetOrderedXformOps()}
        return ops.get(UsdGeom.XformOp.TypeTranslate), ops.get(UsdGeom.XformOp.TypeOrient), ops.get(UsdGeom.XformOp.TypeScale)

    def _get(self, path):
        prim = self.stage.GetPrimAtPath(path)
        t, o, s = self._ops(prim)
        if t is None or o is None or s is None:
            return None
        q = o.Get()
        R = quat_to_R(q.GetReal(), *q.GetImaginary())
        return R, np.array(t.Get(), float), np.array(s.Get(), float)

    def _set(self, path, R, t, s=None) -> None:
        top, oop, sop = self._ops(self.stage.GetPrimAtPath(path))
        top.Set(Gf.Vec3d(*map(float, t)))
        w, x, y, z = R_to_quat(R)
        oop.Set(Gf.Quatf(w, x, y, z) if oop.GetPrecision() == UsdGeom.XformOp.PrecisionFloat else Gf.Quatd(w, x, y, z))
        if s is not None:
            sop.Set(Gf.Vec3f(*map(float, s)))

    def _kinematic(self, path, on: bool) -> None:
        prim = self.stage.GetPrimAtPath(path)
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            body = UsdPhysics.RigidBodyAPI(prim)
            body.CreateKinematicEnabledAttr().Set(on)
            if not on:
                body.CreateVelocityAttr().Set(Gf.Vec3f(0.0))
                body.CreateAngularVelocityAttr().Set(Gf.Vec3f(0.0))

    def _pick(self, p: np.ndarray) -> str | None:
        root = self.stage.GetPrimAtPath(ROOT)
        best = None
        for prim in (root.GetChildren() if root else []):
            path = str(prim.GetPath())
            pose = self._get(path)
            if pose is None:
                continue
            R, t, s = pose
            local = R.T @ (p - t)
            if np.all(np.abs(local) <= np.abs(s) / 2 + REACH):
                vol = float(np.prod(np.abs(s)))
                if best is None or vol < best[0]:
                    best = (vol, path)
        return None if best is None else best[1]

    # ------------------------------------------------------------------ per frame
    def update(self, hands: dict) -> None:
        for side, h in hands.items():
            grabbing = h is not None and h.grabbing
            started = grabbing and not self._was.get(side, False)
            self._was[side] = grabbing
            if side in self.held and not grabbing:
                self._release(side, hands)
            elif started and side not in self.held:
                other = "left" if side == "right" else "right"
                path = self._pick(h.grip)
                if path is not None and self.held.get(other, (None,))[0] == path:
                    self.held[side] = (path, None)
                    self._start_two(path, hands)
                elif path is not None:
                    self._kinematic(path, True)
                    self._attach(side, path, h)
        if self.two is not None:
            self._move_two(hands)
        else:
            for side, (path, rel) in self.held.items():
                h = hands[side]
                if rel is not None and h is not None:
                    T = np.eye(4)
                    T[:3, :3], T[:3, 3] = h.rot, h.grip
                    W = T @ rel
                    self._set(path, W[:3, :3], W[:3, 3])

    def _attach(self, side, path, h) -> None:
        R, t, _ = self._get(path)
        H, O = np.eye(4), np.eye(4)
        H[:3, :3], H[:3, 3] = h.rot, h.grip
        O[:3, :3], O[:3, 3] = R, t
        self.held[side] = (path, np.linalg.inv(H) @ O)
        self.last = path

    def _start_two(self, path, hands) -> None:
        R, t, s = self._get(path)
        a, b = hands["left"].grip, hands["right"].grip
        self.two = (path, (a + b) / 2, b - a, R, t, s)

    def _move_two(self, hands) -> None:
        path, c0, v0, R0, t0, s0 = self.two
        a, b = hands["left"], hands["right"]
        if a is None or b is None:
            return
        c, v = (a.grip + b.grip) / 2, b.grip - a.grip
        k = float(np.linalg.norm(v) / max(np.linalg.norm(v0), 1e-3))
        k = float(np.clip(k, SIZE_MIN / max(np.min(np.abs(s0)), 1e-6), SIZE_MAX / max(np.max(np.abs(s0)), 1e-6)))
        Rd = rot_between(v0, v)
        self._set(path, Rd @ R0, c + k * (Rd @ (t0 - c0)), s0 * k)

    def _release(self, side, hands) -> None:
        path, _ = self.held.pop(side)
        if self.two is not None:  # the other hand keeps holding it
            self.two = None
            other = "left" if side == "right" else "right"
            if other in self.held and hands.get(other) is not None:
                self._attach(other, path, hands[other])
                return
        if not any(p == path for p, _ in self.held.values()):
            self._kinematic(path, False)

    def release_all(self) -> None:
        for path, _ in self.held.values():
            self._kinematic(path, False)
        self.held, self.two = {}, None

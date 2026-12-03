"""Objects other programs draw in the twin: visualization_msgs/MarkerArray on /twin/objects.

A detector or a demo can show what it sees without touching the twin. Supported markers:
CUBE, SPHERE and CYLINDER, in fr3_link0 (the robot base; also an empty frame_id) or world,
keyed by (ns, id). scale is the full size (sphere: diameter; cylinder: diameter x, y and height z),
as in RViz. ADD / MODIFY creates or moves one, DELETE and DELETEALL remove them.

A marker disappears when nothing updates it for its lifetime (default 2 s), so a stopped publisher
leaves nothing behind. They are visual only: no colliders (the sim arm cannot push them and Haptic
does not push back on them), and Save layout does not store them. Nobody publishing = nothing drawn.
"""

from __future__ import annotations

import re
import time
from collections import deque

import numpy as np
from pxr import Gf, UsdGeom
from visualization_msgs.msg import Marker, MarkerArray

ROOT = "/World/external"
TOPIC = "/twin/objects"
DEFAULT_LIFETIME = 2.0  # s
SHAPES = {Marker.CUBE: "box", Marker.SPHERE: "sphere", Marker.CYLINDER: "cylinder"}
BASE_FRAMES = ("", "fr3_link0", "base")


def _quat_matrix(x: float, y: float, z: float, w: float) -> np.ndarray:
    n = np.sqrt(x * x + y * y + z * z + w * w) or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class ExternalObjects:
    def __init__(self, stage, node, world_T_base: np.ndarray, note=None):
        self.stage, self.world_T_base = stage, world_T_base
        self.note = note or (lambda text, warn=False: None)
        UsdGeom.Xform.Define(stage, ROOT)
        self.items: dict[tuple[str, int], dict] = {}  # (ns, id) -> {"path", "shape", "expires"}
        self.pending: deque = deque(maxlen=50)
        self._warned: set[str] = set()
        # a Python callable: rclpy inspects the callback's signature, which builtins like deque.append lack
        node.create_subscription(MarkerArray, TOPIC, lambda msg: self.pending.append(msg), 10)

    def paths(self) -> list[str]:
        return [it["path"] for it in self.items.values()]

    def update(self) -> None:
        """Apply received markers and drop expired ones (call once per frame, after spinning)."""
        now = time.monotonic()
        while self.pending:
            for m in self.pending.popleft().markers:
                self._apply(m, now)
        for key in [k for k, it in self.items.items() if now > it["expires"]]:
            self._remove(key)

    def clear(self) -> None:
        for key in list(self.items):
            self._remove(key)

    # ------------------------------------------------------------------ internals
    def _apply(self, m: Marker, now: float) -> None:
        if m.action == Marker.DELETEALL:
            for key in [k for k in self.items if not m.ns or k[0] == m.ns]:
                self._remove(key)
            return
        key = (m.ns, m.id)
        if m.action == Marker.DELETE:
            self._remove(key)
            return
        shape = SHAPES.get(m.type)
        frame = m.header.frame_id
        p, q, s = m.pose.position, m.pose.orientation, m.scale
        finite = np.all(np.isfinite([p.x, p.y, p.z, q.x, q.y, q.z, q.w, s.x, s.y, s.z]))
        if shape is None or (frame not in BASE_FRAMES and frame != "world") or not finite:
            why = f"type {m.type}" if shape is None else f"frame '{frame}'" if finite else "non-finite pose or size"
            if why not in self._warned:
                self._warned.add(why)
                self.note(f"{TOPIC}: marker ignored ({why}); drawn are cubes, spheres, cylinders in fr3_link0 or world", True)
            return
        it = self.items.get(key)
        if it is not None and it["shape"] != shape:
            self._remove(key)
            it = None
        if it is None:
            it = {"path": self._create(key, shape), "shape": shape}
            self.items[key] = it
        lifetime = m.lifetime.sec + m.lifetime.nanosec * 1e-9
        it["expires"] = now + (lifetime if lifetime > 0 else DEFAULT_LIFETIME)
        T = np.eye(4)
        T[:3, :3] = _quat_matrix(q.x, q.y, q.z, q.w)
        T[:3, 3] = (p.x, p.y, p.z)
        if frame != "world":
            T = self.world_T_base @ T
        quat = Gf.Matrix4d(T.T.tolist()).ExtractRotationQuat()
        prim = self.stage.GetPrimAtPath(it["path"])
        xf = UsdGeom.Xformable(prim)
        ops = xf.GetOrderedXformOps()
        ops[0].Set(Gf.Vec3d(*map(float, T[:3, 3])))
        ops[1].Set(Gf.Quatf(float(quat.GetReal()), *map(float, quat.GetImaginary())))
        ops[2].Set(Gf.Vec3f(float(s.x), float(s.y), float(s.z)))
        UsdGeom.Gprim(prim).GetDisplayColorAttr().Set([Gf.Vec3f(float(m.color.r), float(m.color.g), float(m.color.b))])

    def _create(self, key: tuple[str, int], shape: str) -> str:
        name = re.sub(r"[^A-Za-z0-9_]", "_", f"{key[0] or 'obj'}_{key[1]}")
        if name[0].isdigit():
            name = "_" + name
        path = f"{ROOT}/{name}"
        geom = {"box": UsdGeom.Cube, "cylinder": UsdGeom.Cylinder, "sphere": UsdGeom.Sphere}[shape].Define(self.stage, path)
        if shape == "box":
            geom.CreateSizeAttr(1.0)
        else:
            geom.CreateRadiusAttr(0.5)
        if shape == "cylinder":
            geom.CreateHeightAttr(1.0)
            geom.CreateAxisAttr("Z")
        geom.CreateDisplayColorAttr([Gf.Vec3f(0.5, 0.5, 0.5)])
        xf = UsdGeom.Xformable(geom)
        xf.AddTranslateOp()
        xf.AddOrientOp()
        xf.AddScaleOp()
        return path

    def _remove(self, key: tuple[str, int]) -> None:
        it = self.items.pop(key, None)
        if it is not None and self.stage.GetPrimAtPath(it["path"]):
            self.stage.RemovePrim(it["path"])

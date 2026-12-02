"""Objects you put in the twin's scene: boxes, cylinders and spheres with colliders.

Each object lives under /World/objects. Its geometry is unit-sized (cube of 1 m, sphere and
cylinder of 1 m diameter) and its dimensions are the scale, so moving, rotating or scaling it
with the viewport gizmo (W / E / R) is all there is to edit. An object is either
- fixed: a static collider; the simulated arm cannot push it or pass through it, or
- movable: a rigid body (with mass) that the arm can push and that falls under gravity.

The layout can be saved to config/objects.yaml and is loaded at startup. Objects added with
Isaac Sim's own menus (Create > Shape, then Add > Physics) work too but are not saved.
"""

from __future__ import annotations

import os

import numpy as np
import yaml
from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics

ROOT = "/World/objects"
SHAPES = {  # default dimensions (x, y, z) in m, colour
    "box": ((0.06, 0.06, 0.06), (0.85, 0.35, 0.15)),
    "cylinder": ((0.06, 0.06, 0.15), (0.20, 0.45, 0.85)),
    "sphere": ((0.08, 0.08, 0.08), (0.25, 0.70, 0.30)),
}
MASS = 0.2           # kg, movable objects
SLOTS = [(0.28, y) for y in (-0.20, -0.07, 0.07, 0.20)]  # where new objects appear, robot base frame (m)


class SceneObjects:
    def __init__(self, stage, world_T_base: np.ndarray, layout_file: str):
        self.stage, self.world_T_base, self.layout_file = stage, world_T_base, layout_file
        UsdGeom.Xform.Define(stage, ROOT)
        self.count = 0

    # ------------------------------------------------------------------ queries
    def paths(self) -> list[str]:
        root = self.stage.GetPrimAtPath(ROOT)
        return [str(p.GetPath()) for p in root.GetChildren()] if root else []

    def is_object(self, path: str) -> bool:
        return path.startswith(ROOT + "/") and path.count("/") == ROOT.count("/") + 1

    # ------------------------------------------------------------------ edit
    def add(self, shape: str, fixed: bool = True, translate=None, orient=None, scale=None, color=None) -> str:
        """Add an object. Without a position it goes on the table in front of the robot."""
        dims, default_color = SHAPES[shape]
        scale = np.array(scale if scale is not None else dims, float)
        if translate is None:
            x, y = SLOTS[self.count % len(SLOTS)]
            translate = (self.world_T_base @ np.array([x, y, scale[2] / 2.0 + 0.001, 1.0]))[:3]
        self.count += 1
        path = self._free_path(shape)
        geom = {"box": UsdGeom.Cube, "cylinder": UsdGeom.Cylinder, "sphere": UsdGeom.Sphere}[shape].Define(self.stage, path)
        if shape == "box":
            geom.CreateSizeAttr(1.0)
        elif shape == "sphere":
            geom.CreateRadiusAttr(0.5)
        else:
            geom.CreateRadiusAttr(0.5)
            geom.CreateHeightAttr(1.0)
            geom.CreateAxisAttr("Z")
        geom.CreateDisplayColorAttr([Gf.Vec3f(*(color or default_color))])
        xf = UsdGeom.Xformable(geom)
        xf.AddTranslateOp().Set(Gf.Vec3d(*map(float, translate)))
        xf.AddOrientOp().Set(Gf.Quatf(*map(float, orient)) if orient is not None else Gf.Quatf(1.0))
        xf.AddScaleOp().Set(Gf.Vec3f(*map(float, scale)))
        prim = geom.GetPrim()
        prim.CreateAttribute("twin:shape", Sdf.ValueTypeNames.String).Set(shape)
        self.set_fixed(path, fixed)
        return path

    def set_fixed(self, path: str, fixed: bool) -> None:
        prim = self.stage.GetPrimAtPath(path)
        UsdPhysics.CollisionAPI.Apply(prim)
        PhysxSchema.PhysxCollisionAPI.Apply(prim).CreateContactOffsetAttr(0.002)
        if fixed:
            if prim.HasAPI(UsdPhysics.RigidBodyAPI):
                prim.RemoveAPI(UsdPhysics.RigidBodyAPI)
            if prim.HasAPI(UsdPhysics.MassAPI):
                prim.RemoveAPI(UsdPhysics.MassAPI)
        else:
            UsdPhysics.RigidBodyAPI.Apply(prim)
            UsdPhysics.MassAPI.Apply(prim).CreateMassAttr(MASS)
        prim.CreateAttribute("twin:fixed", Sdf.ValueTypeNames.Bool).Set(bool(fixed))

    def delete(self, paths) -> int:
        n = 0
        for path in paths:
            if self.is_object(path) and self.stage.GetPrimAtPath(path):
                self.stage.RemovePrim(path)
                n += 1
        return n

    def delete_all(self) -> int:
        return self.delete(self.paths())

    def _free_path(self, shape: str) -> str:
        i = 1
        while self.stage.GetPrimAtPath(f"{ROOT}/{shape}_{i}"):
            i += 1
        return f"{ROOT}/{shape}_{i}"

    # ------------------------------------------------------------------ layout file
    def save(self) -> int:
        items = []
        for path in self.paths():
            prim = self.stage.GetPrimAtPath(path)
            shape = prim.GetAttribute("twin:shape").Get() if prim.HasAttribute("twin:shape") else None
            if shape not in SHAPES:
                continue  # made with Isaac Sim's menus: not saved
            m = Gf.Transform(UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default()))
            q = m.GetRotation().GetQuat()
            color = UsdGeom.Gprim(prim).GetDisplayColorAttr().Get()
            items.append({
                "name": prim.GetName(),
                "shape": shape,
                "fixed": bool(prim.GetAttribute("twin:fixed").Get()),
                "position": [round(float(v), 4) for v in m.GetTranslation()],
                "orientation_wxyz": [round(float(v), 5) for v in (q.GetReal(), *q.GetImaginary())],
                "size": [round(float(v), 4) for v in m.GetScale()],
                "color": [round(float(v), 3) for v in color[0]] if color else None,
            })
        os.makedirs(os.path.dirname(self.layout_file), exist_ok=True)
        with open(self.layout_file, "w") as f:
            f.write("# Scene objects of the FR3 twin (world frame, m). Written by the panel's Save layout.\n")
            yaml.safe_dump({"objects": items}, f, sort_keys=False)
        return len(items)

    def load(self) -> int:
        if not os.path.exists(self.layout_file):
            return 0
        with open(self.layout_file) as f:
            items = (yaml.safe_load(f) or {}).get("objects") or []
        for it in items:
            if it.get("shape") in SHAPES:
                self.add(it["shape"], bool(it.get("fixed", True)), it.get("position"), it.get("orientation_wxyz"),
                         it.get("size"), it.get("color"))
        return len(items)

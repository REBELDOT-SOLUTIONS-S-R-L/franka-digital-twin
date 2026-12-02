"""Convert assets/fr3/fr3.urdf (generated from the real robot's franka_description) to USD.

Run through ./run.sh build-robot. The resulting assets/fr3/fr3.usd is a fixed-base
articulation whose prim, link and joint names match the URDF (fr3_link0..8, fr3_hand,
fr3_hand_tcp, fr3_joint1..7, fr3_finger_joint1/2), with position drives tuned so the
twin can track joint commands from the real robot.
"""

import argparse
import math
import os
import sys

from isaacsim import SimulationApp

PROJECT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, PROJECT_DIR)

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--urdf", default=os.path.join(PROJECT_DIR, "assets/fr3/fr3.urdf"))
parser.add_argument("--out", default=os.path.join(PROJECT_DIR, "assets/fr3/fr3.usd"))
args = parser.parse_args()

app = SimulationApp({"headless": True})

import omni.kit.app  # noqa: E402
import omni.kit.commands  # noqa: E402
from pxr import PhysxSchema, Usd, UsdPhysics  # noqa: E402

from twin.config import load_config  # noqa: E402

cfg = load_config()
drives = cfg["robot"]["drives"]

omni.kit.app.get_app().get_extension_manager().set_extension_enabled_immediate("isaacsim.asset.importer.urdf", True)

_, import_config = omni.kit.commands.execute("URDFCreateImportConfig")
import_config.merge_fixed_joints = False  # keep fr3_hand_tcp / fr3_link8 frames for TF
import_config.fix_base = True  # bolted to the table
import_config.import_inertia_tensor = True  # use franka_description inertials
import_config.convex_decomp = False
import_config.self_collision = False
import_config.collision_from_visuals = False
import_config.make_default_prim = True
import_config.create_physics_scene = False
import_config.distance_scale = 1.0
import_config.parse_mimic = True  # fr3_finger_joint2 mimics fr3_finger_joint1

if os.path.exists(args.out):
    os.remove(args.out)
status, prim_path = omni.kit.commands.execute(
    "URDFParseAndImportFile", urdf_path=args.urdf, import_config=import_config, dest_path=args.out
)
if not status:
    sys.exit(f"URDF import failed for {args.urdf}")

stage = Usd.Stage.Open(args.out)
root = stage.GetDefaultPrim()
print(f"[build] imported {args.urdf} -> {args.out} (default prim {root.GetPath()})")

# Angular USD drives use degrees: stiffness [N*m/deg], damping [N*m*s/deg].
DEG = math.pi / 180.0
summary = []
for prim in stage.Traverse():
    name = prim.GetName()
    if prim.IsA(UsdPhysics.RevoluteJoint) and name in drives["arm"]["max_force"]:
        d = UsdPhysics.DriveAPI.Apply(prim, "angular")
        d.CreateTypeAttr().Set("force")
        d.CreateStiffnessAttr().Set(drives["arm"]["stiffness"] * DEG)
        d.CreateDampingAttr().Set(drives["arm"]["damping"] * DEG)
        d.CreateMaxForceAttr().Set(drives["arm"]["max_force"][name])
        summary.append((name, "angular", d))
    elif prim.IsA(UsdPhysics.PrismaticJoint) and name.startswith("fr3_finger_joint"):
        if prim.HasAPI(PhysxSchema.PhysxMimicJointAPI, "rotX") or any(
            "PhysxMimicJointAPI" in s for s in prim.GetAppliedSchemas()
        ):
            summary.append((name, "mimic", None))
            continue
        d = UsdPhysics.DriveAPI.Apply(prim, "linear")
        d.CreateTypeAttr().Set("force")
        d.CreateStiffnessAttr().Set(drives["gripper"]["stiffness"])
        d.CreateDampingAttr().Set(drives["gripper"]["damping"])
        d.CreateMaxForceAttr().Set(drives["gripper"]["max_force"])
        summary.append((name, "linear", d))

# Frame-only links (base, fr3_link8, fr3_hand_tcp, accelerometer frames) have no
# inertial in the URDF. Mass 0 would make PhysX fall back to a default (1 kg) per
# link, so give them an explicit negligible mass instead.
for prim in stage.Traverse():
    if prim.HasAPI(UsdPhysics.RigidBodyAPI):
        mass_api = UsdPhysics.MassAPI.Apply(prim)
        if not mass_api.GetMassAttr().Get():
            mass_api.CreateMassAttr().Set(1e-3)
            mass_api.CreateDiagonalInertiaAttr().Set((1e-7, 1e-7, 1e-7))

art = PhysxSchema.PhysxArticulationAPI.Apply(
    next(p for p in stage.Traverse() if p.HasAPI(UsdPhysics.ArticulationRootAPI))
)
art.CreateSolverPositionIterationCountAttr().Set(32)
art.CreateSolverVelocityIterationCountAttr().Set(4)
art.CreateEnabledSelfCollisionsAttr().Set(False)

stage.GetRootLayer().Save()

for name, kind, d in summary:
    if d is None:
        print(f"[build] {name:20s} mimic of fr3_finger_joint1 (no drive)")
    else:
        print(
            f"[build] {name:20s} {kind:7s} stiffness={d.GetStiffnessAttr().Get():.4g} "
            f"damping={d.GetDampingAttr().Get():.4g} maxForce={d.GetMaxForceAttr().Get():.4g}"
        )
total = 0.0
for prim in stage.Traverse():
    if prim.HasAPI(UsdPhysics.RigidBodyAPI):
        mass = UsdPhysics.MassAPI(prim).GetMassAttr().Get() if prim.HasAPI(UsdPhysics.MassAPI) else None
        total += mass or 0.0
        print(f"[build] link {prim.GetName():32s} mass={mass}")
print(f"[build] total mass {total:.3f} kg")
print("[build] articulation root:", art.GetPath())
print("[build] layers:", [l.identifier for l in stage.GetLayerStack()], "sublayers:", stage.GetRootLayer().subLayerPaths)
app.close()

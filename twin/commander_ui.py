"""Twin side of the sim-to-real link: a target you pose in Isaac Sim, and a panel that asks
fr3_twin_commander (on the robot laptop) to move the real FR3 there, in one of two modes:

- Move, then confirm: plan, preview, arm, execute.
- Live follow: toggle it on (the target jumps to the robot), arm, and the robot follows the
  target as you move it. The target turns red when the commander refuses to follow it.

Both need the robot in "follow" mode. The Mode row switches the arm controller on the robot
(through the commander): Idle (the robot holds still), Follow (the twin moves it), Freedrive
(zero torque, move the arm by hand; the target is hidden and the twin just mirrors the arm).

- Gripper target (/World/gripper_target): a copy of the Franka Hand. Drag it (W / E), or snap it onto
  an object's surface or centre; the target arm follows by IK. Its frame is the TCP with +Z pointing
  out of the back of the hand, so surface snap (which aligns +Z with the surface normal) makes the
  gripper approach the surface head-on.
- Target arm: translucent FR3 without physics, posed by forward kinematics (the same model the
  commander checks with). Its own hand is shown only while previewing.
- Panel "FR3 Twin Commander": target, joint sliders, plan / preview, live follow, arm, execute, STOP.
  All checks and the motion itself happen in the commander; this side only proposes goals.
"""

from __future__ import annotations

import json
import math
import time

import carb.settings
import numpy as np
import omni.ui as ui
import omni.usd
import rclpy
from isaacsim.core.utils.extensions import enable_extension
from pxr import Gf, Kind, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade, Vt
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from trajectory_msgs.msg import JointTrajectory

from fr3_twin_commander.kinematics import ARM_JOINTS, FINGER_JOINT, TCP_LINK, FR3Model

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
LATEST = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
HAND_LINKS = ("fr3_hand", "fr3_leftfinger", "fr3_rightfinger")
FLIP = np.diag([1.0, -1.0, -1.0, 1.0])  # TCP <-> grasp frame (180 deg about x): +Z out of the back of the hand

MODES = {"idle": "Idle", "follow": "Follow", "freedrive": "Freedrive"}  # commander mode: button label

SNAP = "/exts/omni.kit.manipulator.tool.snap"
SNAP_MODES = {  # label: (enabled, providers, conform to the surface normal)
    "Snap off": (False, [], False),
    "Snap to surface": (True, ["Surface (Framebuffer Based)"], True),
    "Snap to object centre": (True, ["Prim (Framebuffer Based)"], False),
}


def _np_from_gf(m: Gf.Matrix4d) -> np.ndarray:
    return np.array(m, dtype=float).T  # USD matrices are row-vector (transposed)


def _gf_from_np(t: np.ndarray) -> Gf.Matrix4d:
    return Gf.Matrix4d(t.T.tolist())


def _material(stage: Usd.Stage, path: str, color, opacity: float) -> UsdShade.Material:
    mat = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, path + "/shader")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
    shader.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color) * 0.25)
    shader.CreateInput("opacity", Sdf.ValueTypeNames.Float).Set(opacity)
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.6)
    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    return mat


def _visual_copy(root: Usd.Prim, mat: UsdShade.Material) -> None:
    """Turn a referenced piece of the robot into visuals only, in one material.

    Collision meshes sit inside instanced prims (PrimRange does not enter them), so each whole
    "collisions" prim is deactivated; otherwise they stay as static colliders that push the
    mirrored arm. Visuals are de-instanced so the material can be bound on every mesh and face
    subset (link5, link7 and the hand bind materials per subset).
    """
    for prim in list(Usd.PrimRange(root)):
        if prim.IsA(UsdPhysics.Joint) or prim.GetName() == "collisions":
            prim.SetActive(False)
            continue
        for api in (UsdPhysics.RigidBodyAPI, UsdPhysics.MassAPI, UsdPhysics.CollisionAPI,
                    UsdPhysics.MeshCollisionAPI, UsdPhysics.ArticulationRootAPI):
            if prim.HasAPI(api):
                prim.RemoveAPI(api)
    for prim in Usd.PrimRange(root):
        if prim.IsInstanceable():
            prim.SetInstanceable(False)
    UsdShade.MaterialBindingAPI.Apply(root).Bind(mat, UsdShade.Tokens.strongerThanDescendants)
    for prim in Usd.PrimRange(root):
        if prim.IsA(UsdGeom.Mesh) or prim.IsA(UsdGeom.Subset):
            UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat, UsdShade.Tokens.strongerThanDescendants)


# ---------------------------------------------------------------------------- scene objects
class TargetArm:
    """Visual-only copy of the robot, posed from joint values."""

    def __init__(self, stage, usd_path, prim_path, world_T_base, model: FR3Model, mat):
        self.stage, self.model, self.path = stage, model, prim_path
        root = stage.DefinePrim(prim_path, "Xform")
        root.GetReferences().AddReference(usd_path)
        xf = UsdGeom.Xformable(root)
        xf.ClearXformOpOrder()
        xf.AddTransformOp().Set(_gf_from_np(world_T_base))
        _visual_copy(root, mat)
        # The importer puts every URDF link directly under the robot root; pose each by FK.
        link_names = {model.root} | {j.child for j in model.joints.values()}
        self.links = {}
        for child in root.GetChildren():
            if child.GetName() in link_names:
                x = UsdGeom.Xformable(child)
                x.ClearXformOpOrder()
                self.links[child.GetName()] = x.AddTransformOp()
        self.hand_visible = None

    def set_pose(self, q: np.ndarray, finger: float) -> None:
        poses = self.model.fk(q, finger)
        for name, op in self.links.items():
            if name in poses:
                op.Set(_gf_from_np(poses[name]))

    def set_hand_visible(self, visible: bool) -> None:
        if visible == self.hand_visible:
            return
        self.hand_visible = visible
        for name in HAND_LINKS:
            img = UsdGeom.Imageable(self.stage.GetPrimAtPath(f"{self.path}/{name}"))
            img.MakeVisible() if visible else img.MakeInvisible()


class GripperTarget:
    """Draggable copy of the Franka Hand; its transform is the grasp frame (TCP @ FLIP)."""

    def __init__(self, stage, usd_path, path, model: FR3Model, mat):
        self.model = model
        xf = UsdGeom.Xform.Define(stage, path)
        self.prim = xf.GetPrim()
        Usd.ModelAPI(self.prim).SetKind(Kind.Tokens.component)  # viewport picks the whole gripper
        self.xf = xf
        self.op = xf.AddTransformOp()
        self.parts = {}
        for link in HAND_LINKS:
            part = stage.DefinePrim(f"{path}/{link.replace('fr3_', '')}", "Xform")
            part.GetReferences().AddReference(usd_path, f"/fr3/{link}")
            _visual_copy(part, mat)
            x = UsdGeom.Xformable(part)
            x.ClearXformOpOrder()
            self.parts[link] = x.AddTransformOp()
        pivot = UsdGeom.Sphere.Define(stage, path + "/tcp")
        pivot.CreateRadiusAttr(0.004)
        pivot.CreateDisplayColorAttr([Gf.Vec3f(1.0, 1.0, 1.0)])
        self.finger = None

    def set_fingers(self, finger: float) -> None:
        if finger == self.finger:
            return
        self.finger = finger
        poses = self.model.fk(np.zeros(7), finger)
        grasp_inv = np.linalg.inv(poses[TCP_LINK] @ FLIP)
        for link, op in self.parts.items():
            op.Set(_gf_from_np(grasp_inv @ poses[link]))

    def world(self) -> np.ndarray:
        return _np_from_gf(self.xf.ComputeLocalToWorldTransform(Usd.TimeCode.Default()))

    def set_world(self, world_T: np.ndarray) -> None:
        self.xf.ClearXformOpOrder()
        self.op = self.xf.AddTransformOp()
        self.op.Set(_gf_from_np(world_T))


# ---------------------------------------------------------------------------- ROS link
class CommanderLink:
    def __init__(self, ns: str, state_topics: list[str]):
        if not rclpy.ok():
            rclpy.init()
        self.node = rclpy.create_node("isaac_twin_commander_ui")
        self.executor = rclpy.executors.SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.q_real = None
        self.finger_real = None
        self.q_time = 0.0
        self.status: dict | None = None
        self.status_time = 0.0
        self.plan: JointTrajectory | None = None
        for topic in state_topics:
            self.node.create_subscription(JointState, topic, self._on_joints, LATEST)
        self.node.create_subscription(String, f"{ns}/status", self._on_status, LATCHED)
        self.node.create_subscription(JointTrajectory, f"{ns}/plan", self._on_plan, LATCHED)
        self.goal_pub = self.node.create_publisher(JointState, f"{ns}/goal", 1)
        self.arm_cli = self.node.create_client(SetBool, f"{ns}/arm")
        self.exec_cli = self.node.create_client(Trigger, f"{ns}/execute")
        self.stop_cli = self.node.create_client(Trigger, f"{ns}/stop")
        self.follow_cli = self.node.create_client(SetBool, f"{ns}/follow")
        self.follow_pub = self.node.create_publisher(JointState, f"{ns}/follow_goal", 1)
        self.mode_cli = {m: self.node.create_client(Trigger, f"{ns}/mode/{m}") for m in MODES}
        self.last_reply, self.reply_time = "", 0.0

    def _on_joints(self, msg: JointState) -> None:
        pos = dict(zip(msg.name, msg.position))
        if all(j in pos for j in ARM_JOINTS):
            self.q_real = np.array([pos[j] for j in ARM_JOINTS])
            self.q_time = time.monotonic()
        if FINGER_JOINT in pos:
            self.finger_real = float(pos[FINGER_JOINT])

    def _on_status(self, msg: String) -> None:
        self.status, self.status_time = json.loads(msg.data), time.monotonic()

    def _on_plan(self, msg: JointTrajectory) -> None:
        self.plan = msg

    def reply(self, text: str) -> None:
        self.last_reply, self.reply_time = text, time.monotonic()

    def spin(self) -> None:
        for _ in range(50):  # drain pending callbacks without blocking the render loop
            self.executor.spin_once(timeout_sec=0.0)

    def connected(self) -> bool:
        return self.status is not None and time.monotonic() - self.status_time < 2.0

    def state(self) -> str:
        return (self.status or {}).get("state", "?") if self.connected() else "offline"

    def mode(self) -> str | None:
        return (self.status or {}).get("mode") if self.connected() else None

    def send_goal(self, goal_id: str, q: np.ndarray, finger: float) -> None:
        msg = JointState(name=list(ARM_JOINTS) + [FINGER_JOINT], position=[float(v) for v in q] + [float(finger)])
        msg.header.frame_id = goal_id
        msg.header.stamp = self.node.get_clock().now().to_msg()
        self.goal_pub.publish(msg)

    def send_follow(self, q: np.ndarray, finger: float) -> None:
        msg = JointState(name=list(ARM_JOINTS) + [FINGER_JOINT], position=[float(v) for v in q] + [float(finger)])
        msg.header.stamp = self.node.get_clock().now().to_msg()
        self.follow_pub.publish(msg)

    def call(self, client, request, label: str) -> None:
        if not client.service_is_ready():
            self.reply(f"{label}: commander not reachable")
            return
        future = client.call_async(request)
        future.add_done_callback(lambda f: self.reply(f"{label}: {f.result().message}"))

    def shutdown(self) -> None:
        self.executor.shutdown()
        self.node.destroy_node()


# ---------------------------------------------------------------------------- controller + panel
class TwinCommander:
    def __init__(self, stage, cfg: dict, usd_path: str, world_T_base: np.ndarray, urdf_path: str, q_init: np.ndarray):
        c = cfg["commander"]
        self.stage, self.world_T_base = stage, world_T_base
        self.base_T_world = np.linalg.inv(world_T_base)
        self.model = FR3Model.from_urdf(urdf_path, load_collision=False)
        lo, hi, _ = self.model.arm_limits()
        self.q_lo, self.q_hi = lo + 0.02, hi - 0.02
        arm_mat = _material(stage, c["target_prim"] + "_material", c["target_color"], c["target_opacity"])
        grip_mat = _material(stage, c["gripper_prim"] + "_material", c["target_color"], c["gripper_opacity"])
        self.color = tuple(c["target_color"])
        self._shaders = [UsdShade.Shader.Get(stage, c[k] + "_material/shader") for k in ("target_prim", "gripper_prim")]
        self._tint = self.color
        self.arm = TargetArm(stage, usd_path, c["target_prim"], world_T_base, self.model, arm_mat)
        self.gripper = GripperTarget(stage, usd_path, c["gripper_prim"], self.model, grip_mat)
        self.q_target = np.clip(np.array(q_init[:7], float), self.q_lo, self.q_hi)
        self.finger_target = 0.04
        self.gripper.set_fingers(self.finger_target)
        self._set_gripper_world(self.world_T_base @ self.model.tcp(self.q_target) @ FLIP)
        self.ik_error = (0.0, 0.0)
        self.path = UsdGeom.BasisCurves.Define(stage, c["path_prim"])
        self.path.CreateTypeAttr(UsdGeom.Tokens.linear)
        self.path.CreateWidthsAttr(Vt.FloatArray([0.006]))
        self.link = CommanderLink(c["namespace"], c["state_topics"])
        self.goal_id, self.goal_count, self.planned_finger = "", 0, None
        self.planning_since = None
        self.preview_start = None
        self.exec_since, self.exec_duration = None, 0.0
        self.synced_once = False
        self.follow_on = False           # live follow toggle (the commander's mode follows it)
        self._arm_countdown = None       # frames until the arm request, after syncing the target
        self._follow_sent = 0.0
        self._follow_reconciled = 0.0
        self._path_key = "unset"
        self._suppress = False
        self._targets_visible = True
        self._target_paths = (c["target_prim"], c["gripper_prim"])
        self.arm.set_pose(self.q_target, self.finger_target)
        self.arm.set_hand_visible(False)

        ctx = omni.usd.get_context()
        for path in (c["target_prim"], c["path_prim"]):
            ctx.set_pickable(path, False)  # only the gripper target is meant to be grabbed
        enable_extension("omni.kit.manipulator.tool.snap")
        self.settings = carb.settings.get_settings()
        self.settings.set(f"/persistent{SNAP}/conformUpAxis", "Z")
        self.settings.set("/app/transform/operation", "move")
        ctx.get_selection().set_selected_prim_paths([c["gripper_prim"]], True)
        self._build_window()
        self.set_snap("Snap off")

    # -------------------------------------------------------------- actions
    def sync_to_robot(self) -> None:
        if self.link.q_real is None:
            self.link.reply("no real robot joint states yet")
            return
        self.set_joints(self.link.q_real)
        if self.link.finger_real is not None:
            self.set_gripper(self.link.finger_real)
        self.link.reply("target = robot")

    def set_joints(self, q) -> None:
        """Set the target joints directly (sliders); the gripper target follows by FK."""
        self.q_target = np.clip(np.asarray(q, float), self.q_lo, self.q_hi)
        self._set_gripper_world(self.world_T_base @ self.model.tcp(self.q_target) @ FLIP)

    def set_gripper(self, finger: float) -> None:
        self.finger_target = float(np.clip(finger, 0.0, 0.04))
        self.gripper.set_fingers(self.finger_target)

    def move_marker_by(self, dxyz) -> None:
        """Shift the gripper target in the robot base frame (scripts / self-test)."""
        t = self.base_T_world @ self.gripper.world()
        t[:3, 3] += np.asarray(dxyz, float)
        self.gripper.set_world(self.world_T_base @ t)

    def set_snap(self, mode: str) -> None:
        enabled, providers, conform = SNAP_MODES[mode]
        self.settings.set(f"{SNAP}/providerNames", providers)
        self.settings.set(f"/persistent{SNAP}/conformToTarget", conform)
        self.settings.set("/app/viewport/snapEnabled", enabled)
        self.snap_mode = mode

    def plan(self) -> None:
        if self.follow_on:
            self.link.reply("plan: turn live follow off first")
            return
        self.goal_count += 1
        self.goal_id = f"twin-{int(time.time())}-{self.goal_count}"
        self.planned_finger = self.finger_target
        self.planning_since = time.monotonic()
        self.link.send_goal(self.goal_id, self.q_target, self.finger_target)

    def preview(self) -> None:
        if not self.follow_on and self._accepted_plan() is not None:
            self.preview_start = time.monotonic()

    def toggle_arm(self) -> None:
        self.set_armed(self.link.state() not in ("armed", "executing", "following"))

    def set_armed(self, armed: bool) -> None:
        if armed and self.follow_on:
            # Arming live follow must not move the robot: put the target on the robot, stream it
            # for a few frames, then arm (the commander checks that the target is at the robot).
            self.sync_to_robot()
            self._arm_countdown = 6
            return
        self._arm_countdown = None
        self.link.call(self.link.arm_cli, SetBool.Request(data=armed), "arm" if armed else "disarm")

    def set_follow(self, on: bool) -> None:
        """Live follow on: the target jumps to the robot; arm to make the robot follow it."""
        self.follow_on = bool(on)
        self._arm_countdown = None
        self.preview_start = self.planning_since = None
        if self.follow_on:
            self.sync_to_robot()
        if self.follow_model.as_bool != self.follow_on:
            self.follow_model.set_value(self.follow_on)
        self._follow_reconciled = time.monotonic()
        self.link.call(self.link.follow_cli, SetBool.Request(data=self.follow_on), "live follow")

    def execute(self) -> None:
        if self.follow_on:
            self.link.reply("execute: turn live follow off first")
            return
        if self._accepted_plan() is None:
            self.link.reply("execute: plan the current target first")
            return
        self.preview_start = None
        self.link.call(self.link.exec_cli, Trigger.Request(), "execute")

    def stop(self) -> None:
        self.link.call(self.link.stop_cli, Trigger.Request(), "STOP")

    def set_mode(self, mode: str) -> None:
        """Switch the robot's arm controller (the commander disarms first)."""
        if mode != "follow" and self.follow_on:
            self.set_follow(False)
        self.link.call(self.link.mode_cli[mode], Trigger.Request(), f"mode {mode}")

    def _show_targets(self, visible: bool) -> None:
        """Hide the target arm and gripper in freedrive: there is nothing to target."""
        if visible == self._targets_visible:
            return
        self._targets_visible = visible
        for path in self._target_paths:
            img = UsdGeom.Imageable(self.stage.GetPrimAtPath(path))
            img.MakeVisible() if visible else img.MakeInvisible()
        if visible:
            self.sync_to_robot()  # reappear on the arm, wherever the hand left it

    # -------------------------------------------------------------- per frame
    def update(self) -> None:
        self._dock()
        self.link.spin()
        if not self.synced_once and self.link.q_real is not None:
            self.synced_once = True
            self.sync_to_robot()
        g = self.gripper.world()
        if not np.allclose(g, self._gripper_seen, atol=1e-6):
            self._gripper_seen = g  # dragged or snapped: follow by IK
            q, ep, er = self.model.ik(self.base_T_world @ g @ FLIP, self.q_target, margin=0.02)
            self.q_target, self.ik_error = q, (ep, er)
        self._update_follow()
        self._show_targets(self.link.mode() != "freedrive")
        plan = None if self.follow_on else self._accepted_plan()
        if self.planning_since is not None:
            last = (self.link.status or {}).get("last_plan") or {}
            if last.get("id") == self.goal_id or time.monotonic() - self.planning_since > 10.0:
                self.planning_since = None
        self._update_preview(plan)
        self._update_execution()
        self._update_path(plan)
        self._refresh(plan)

    def _update_follow(self) -> None:
        now = time.monotonic()
        if self.follow_on and now - self._follow_sent >= 1.0 / 30.0:
            self._follow_sent = now  # the live target, 30 Hz (the commander brakes if it stops)
            self.link.send_follow(self.q_target, self.finger_target)
        if self._arm_countdown is not None:
            self._arm_countdown -= 1
            if self._arm_countdown <= 0:
                self._arm_countdown = None
                self.link.call(self.link.arm_cli, SetBool.Request(data=True), "arm")
        # Keep the commander's mode in line with the toggle (e.g. after either side restarted).
        st = self.link.status or {}
        if self.link.connected() and bool(st.get("follow")) != self.follow_on and now - self._follow_reconciled > 2.0:
            self._follow_reconciled = now
            self.link.call(self.link.follow_cli, SetBool.Request(data=self.follow_on), "live follow")
        blocked = self.follow_on and self.link.state() == "following" and bool(st.get("follow_blocked"))
        self._set_tint((0.9, 0.1, 0.1) if blocked else self.color)

    def _set_tint(self, color) -> None:
        if color == self._tint:
            return
        self._tint = color
        for shader in self._shaders:
            shader.GetInput("diffuseColor").Set(Gf.Vec3f(*color))
            shader.GetInput("emissiveColor").Set(Gf.Vec3f(*color) * 0.25)

    def _update_preview(self, plan) -> None:
        if self.preview_start is not None and plan is not None:
            t = time.monotonic() - self.preview_start
            times = [p.time_from_start.sec + p.time_from_start.nanosec * 1e-9 for p in plan.points]
            if t > times[-1] + 0.5:  # end reached (after a short hold at the goal)
                if self.loop_model.as_bool:
                    self.preview_start = time.monotonic()
                    return
            else:
                k = min(int(np.searchsorted(times, t)), len(times) - 1)
                self.arm.set_pose(np.array(plan.points[k].positions), self.finger_target)
                self.arm.set_hand_visible(True)
                return
        self.preview_start = None
        self.arm.set_pose(self.q_target, self.finger_target)
        self.arm.set_hand_visible(False)

    def _update_execution(self) -> None:
        executing = self.link.state() == "executing"
        if executing and self.exec_since is None:
            self.exec_since = time.monotonic()
            self.exec_duration = float(((self.link.status or {}).get("last_plan") or {}).get("duration") or 0.0)
        elif not executing:
            self.exec_since = None

    def _accepted_plan(self) -> JointTrajectory | None:
        p = self.link.plan
        if p is None or p.header.frame_id != self.goal_id:
            return None
        if not np.allclose(np.array(p.points[-1].positions), self.q_target, atol=1e-4):
            return None  # target moved since planning
        if self.planned_finger is None or abs(self.planned_finger - self.finger_target) > 1e-4:
            return None  # gripper target changed since planning
        return p

    def _set_gripper_world(self, world_T: np.ndarray) -> None:
        """Place the gripper target where q_target already puts it (no IK needed)."""
        self.gripper.set_world(world_T)
        self._gripper_seen = world_T
        self.ik_error = (0.0, 0.0)

    def _update_path(self, plan) -> None:
        key = None if plan is None else plan.header.frame_id
        if self._path_key == key:
            return
        self._path_key = key
        if plan is None:
            self.path.CreatePointsAttr(Vt.Vec3fArray([]))
            self.path.CreateCurveVertexCountsAttr(Vt.IntArray([]))
            return
        pts = [self.world_T_base @ self.model.tcp(np.array(p.positions)) for p in plan.points]
        start = self.world_T_base @ self.model.tcp(self.link.q_real) if self.link.q_real is not None else pts[0]
        xyz = [start[:3, 3]] + [t[:3, 3] for t in pts]
        self.path.CreatePointsAttr(Vt.Vec3fArray([Gf.Vec3f(*map(float, p)) for p in xyz]))
        self.path.CreateCurveVertexCountsAttr(Vt.IntArray([len(xyz)]))
        self.path.CreateDisplayColorAttr([Gf.Vec3f(0.1, 0.85, 0.2)])

    # -------------------------------------------------------------- UI
    def _build_window(self) -> None:
        self.window = ui.Window("FR3 Twin Commander", width=420, height=720)
        big = {"font_size": 20}
        with self.window.frame:
            with ui.ScrollingFrame():
                with ui.VStack(spacing=6, height=0):
                    self.lbl_conn = ui.Label("")
                    with ui.ZStack(height=20):  # activity bar: progress, or a sweeping block as spinner
                        ui.Rectangle(style={"background_color": 0xFF2A2A2A})
                        with ui.HStack():
                            self.bar_lead = ui.Spacer(width=ui.Percent(0))
                            self.bar = ui.Rectangle(width=ui.Percent(0), style={"background_color": 0xFF3A9A3A})
                            ui.Spacer()
                        self.lbl_activity = ui.Label("", alignment=ui.Alignment.CENTER)
                    self.lbl_info = ui.Label("", word_wrap=True)

                    with ui.CollapsableFrame("Target", height=0):
                        with ui.VStack(spacing=4, height=0):
                            with ui.HStack(height=26, spacing=4):
                                ui.Button("Target = robot", clicked_fn=self.sync_to_robot)
                                self.snap_combo = ui.ComboBox(0, *SNAP_MODES.keys())
                                self.snap_combo.model.add_item_changed_fn(
                                    lambda m, _: self.set_snap(list(SNAP_MODES)[m.get_item_value_model().as_int]))
                            self.lbl_reach = ui.Label("")

                    with ui.CollapsableFrame("Joints", height=0):
                        with ui.VStack(spacing=3, height=0):
                            self.sliders = []
                            for i in range(7):
                                with ui.HStack(height=22):
                                    ui.Label(f"J{i + 1}", width=34)
                                    s = ui.FloatSlider(min=math.degrees(self.q_lo[i]), max=math.degrees(self.q_hi[i]),
                                                       format="%.1f deg")
                                    s.model.add_value_changed_fn(lambda m, i=i: self._on_joint_slider(i, m))
                                    self.sliders.append(s)
                            with ui.HStack(height=22):
                                ui.Label("Grip", width=34)
                                self.grip_slider = ui.FloatSlider(min=0.0, max=80.0, format="%.0f mm")
                                self.grip_slider.model.add_value_changed_fn(self._on_grip_slider)

                    with ui.CollapsableFrame("Plan", height=0):
                        with ui.VStack(spacing=4, height=0):
                            with ui.HStack(height=28, spacing=6):
                                self.plan_button = ui.Button("Plan", clicked_fn=self.plan)
                                self.preview_button = ui.Button("Preview", clicked_fn=self.preview)
                                self.loop_model = ui.SimpleBoolModel(False)
                                with ui.HStack(width=70):
                                    ui.CheckBox(self.loop_model, width=20)
                                    ui.Label("Loop")
                            self.lbl_plan = ui.Label("", word_wrap=True)

                    with ui.CollapsableFrame("Robot", height=0):
                        with ui.VStack(spacing=8, height=0):
                            with ui.HStack(height=30, spacing=4):
                                ui.Label("Mode", width=44)
                                self.mode_buttons = {m: ui.Button(label, clicked_fn=lambda m=m: self.set_mode(m))
                                                     for m, label in MODES.items()}
                                self._mode_colors = {}
                            with ui.HStack(height=30, spacing=6):
                                self.follow_model = ui.SimpleBoolModel(False)
                                self.follow_model.add_value_changed_fn(
                                    lambda m: None if m.as_bool == self.follow_on else self.set_follow(m.as_bool))
                                self.follow_button = ui.Button("", clicked_fn=lambda: self.set_follow(not self.follow_on))
                                self.arm_button = ui.Button("", clicked_fn=self.toggle_arm)
                            with ui.HStack(height=52):
                                ui.Spacer()
                                self.exec_button = ui.Button("EXECUTE", width=150, clicked_fn=self.execute)
                                ui.Spacer(width=14)
                                ui.Button("STOP", width=150, clicked_fn=self.stop,
                                          style={"Button": {"background_color": 0xFF2020C8}, "Button.Label": {**big, "color": 0xFFFFFFFF}})
                                ui.Spacer()

        self._exec_style = {True: {"Button": {"background_color": 0xFF2E7D32}, "Button.Label": {**big, "color": 0xFFFFFFFF}},
                            False: {"Button": {"background_color": 0xFF3A3A3A}, "Button.Label": {**big, "color": 0xFF7A7A7A}}}
        self._buttons_enabled = None
        self._bar_color = 0xFF3A9A3A
        self._dock_countdown = 30  # dock once the viewport window is laid out

    def _dock(self) -> None:
        if self._dock_countdown <= 0:
            return
        self._dock_countdown -= 1
        viewport = ui.Workspace.get_window("Viewport")
        if self._dock_countdown == 0 and viewport is not None:
            # a column right of the viewport instead of floating over it
            self.window.dock_in(viewport, ui.DockPosition.RIGHT, 0.28)

    def _on_joint_slider(self, i: int, model) -> None:
        if self._suppress:
            return
        q = self.q_target.copy()
        q[i] = math.radians(model.as_float)
        self.set_joints(q)

    def _on_grip_slider(self, model) -> None:
        if not self._suppress:
            self.set_gripper(model.as_float / 2000.0)

    def _refresh(self, plan) -> None:
        link, st = self.link, self.link.status or {}
        now = time.monotonic()
        # sliders follow the target (IK / sync) without feeding back
        self._suppress = True
        for s, v in zip(self.sliders, self.q_target):
            if abs(s.model.as_float - math.degrees(v)) > 1e-3:
                s.model.set_value(math.degrees(v))
        if abs(self.grip_slider.model.as_float - self.finger_target * 2000) > 1e-3:
            self.grip_slider.model.set_value(self.finger_target * 2000)
        self._suppress = False

        age = now - link.q_time if link.q_real is not None else None
        state = link.state()
        self.lbl_conn.text = (f"Commander: {state.upper()}" + ("  |  DRY RUN" if st.get("dry_run") and link.connected() else "")
                              + (f"  |  {(link.mode() or '?').upper()}" if link.connected() else "")
                              + "  |  robot joints: " + ("none" if age is None else f"{age * 1000:.0f} ms"))

        # activity bar: executing / previewing show progress, planning sweeps, following shows the lag
        if self.follow_on:
            if state == "following" and link.q_real is not None:
                lag = float(np.linalg.norm(self.model.tcp(self.q_target)[:3, 3] - self.model.tcp(link.q_real)[:3, 3]))
                lag_q = float(np.max(np.abs(self.q_target - link.q_real)))
                self._bar(min(1.0, lag / 0.2))
                self.lbl_activity.text = ("Blocked" if st.get("follow_blocked") else "Following") + \
                    f"  |  robot {lag * 1000:.0f} mm / {math.degrees(lag_q):.1f} deg behind"
            else:
                self._bar(0.0)
                self.lbl_activity.text = "Live follow: arm to start"
        elif self.exec_since is not None:
            t = now - self.exec_since
            if self.exec_duration > 0 and t <= self.exec_duration:
                self._bar(t / self.exec_duration)
                self.lbl_activity.text = f"Executing  {t:.1f} / {self.exec_duration:.1f} s"
            else:
                self._bar(sweep=now)
                self.lbl_activity.text = "Executing gripper"
        elif self.planning_since is not None:
            self._bar(sweep=now)
            self.lbl_activity.text = "Planning"
        elif self.preview_start is not None and plan is not None:
            dur = plan.points[-1].time_from_start.sec + plan.points[-1].time_from_start.nanosec * 1e-9
            self._bar(min(1.0, (now - self.preview_start) / max(dur, 1e-3)))
            self.lbl_activity.text = "Preview" + (" (loop)" if self.loop_model.as_bool else "")
        else:
            self._bar(0.0)
            self.lbl_activity.text = ""

        blocked = self.follow_on and state == "following" and st.get("follow_blocked")
        if blocked:
            self.lbl_info.text = f"Not followed: {blocked}"
        else:
            self.lbl_info.text = link.last_reply if now - link.reply_time < 6.0 else st.get("message", "")
        bar_color = 0xFF3030C0 if blocked else 0xFF3A9A3A
        if bar_color != self._bar_color:
            self._bar_color = bar_color
            self.bar.set_style({"background_color": bar_color})
        ep, er = self.ik_error
        self.lbl_reach.text = ("Reachable" if ep < 2e-3 and er < 2e-2
                               else f"Unreachable: {ep * 1000:.0f} mm / {math.degrees(er):.0f} deg off")
        last = st.get("last_plan") or {}
        if self.follow_on:
            self.lbl_plan.text = "Off during live follow"
        elif plan is not None:
            self.lbl_plan.text = f"OK  {last.get('duration', 0):.1f} s, TCP {last.get('max_tcp_speed', 0):.2f} m/s"
        elif self.goal_id and last.get("id") == self.goal_id and not last.get("ok"):
            self.lbl_plan.text = f"Rejected: {last.get('reason')}"
        else:
            self.lbl_plan.text = "No plan for this target"

        mode, switching = link.mode(), st.get("mode_switching")
        for m, button in self.mode_buttons.items():
            color = 0xFF1E6AB0 if m == mode else 0xFF2A7AA0 if m == switching else 0xFF4A4A4A
            if self._mode_colors.get(m) != color:
                self._mode_colors[m] = color
                button.set_style({"Button": {"background_color": color}})
        armed = state in ("armed", "executing", "following")
        self.arm_button.text = "Armed" if armed else "Disarmed"
        self.arm_button.set_style({"Button": {"background_color": 0xFF1F8A3D if armed else 0xFF4A4A4A}})
        self.follow_button.text = "Live follow ON" if self.follow_on else "Live follow OFF"
        self.follow_button.set_style({"Button": {"background_color": 0xFFB06A1E if self.follow_on else 0xFF4A4A4A}})
        enabled = not self.follow_on
        if enabled != self._buttons_enabled:  # plan / preview / execute are off during live follow
            self._buttons_enabled = enabled
            for button in (self.plan_button, self.preview_button, self.exec_button):
                button.enabled = enabled
            dim = {} if enabled else {"Button.Label": {"color": 0xFF7A7A7A}}
            self.plan_button.set_style(dim)
            self.preview_button.set_style(dim)
            self.exec_button.set_style(self._exec_style[enabled])

    def _bar(self, fraction: float = 0.0, sweep: float | None = None) -> None:
        if sweep is not None:  # indeterminate: a block moving back and forth
            lead, width = 75.0 * (0.5 + 0.5 * math.sin(sweep * 4.0)), 25.0
        else:
            lead, width = 0.0, 100.0 * max(0.0, min(1.0, fraction))
        self.bar_lead.width = ui.Percent(lead)
        self.bar.width = ui.Percent(width)

    def shutdown(self) -> None:
        self.set_snap("Snap off")
        self.link.shutdown()

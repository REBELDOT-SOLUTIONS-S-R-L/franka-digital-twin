"""Twin side of the sim-to-real link: the target you pose in Isaac Sim, and the "FR3 Twin" panel.

The panel has one list of modes. Each sets the robot's arm controller (through fr3_twin_commander,
on the robot laptop), which targets are shown, and which controls are offered:

  Monitor    robot holds still (robot mode idle)            no target    gripper open / close
  Plan       twin moves it after you confirm (mode twin)    target       plan, preview, Execute (click twice)
  Follow     twin moves it continuously (mode twin)         gripper      Start following / Pause
  Freedrive  you move it by hand (mode freedrive)           no target    gripper open / close
  Haptic     you move it by hand; scene objects push back   no target    stiffness, contact, gripper
             (mode haptic; twin.haptic sends sim arm - real arm to fr3_haptic_controller)

The panel follows the commander: a mode changed elsewhere (fr3twin mode) or refused shows up here.
Whether the commander may move the robot at all (live or simulation only) is decided on the robot
PC (`fr3twin start --live`); the header shows it.

- Gripper target (/World/gripper_target): a copy of the Franka Hand. Drag it (W / E), or snap it onto
  an object's surface or centre; the target arm follows by IK. Its frame is the TCP with +Z pointing
  out of the back of the hand, so surface snap (which aligns +Z with the surface normal) makes the
  gripper approach the surface head-on.
- Target arm: translucent FR3 without physics, posed by forward kinematics (the same model the
  commander checks with). Its own hand is shown only while previewing. In Follow it is shown only
  while the robot lags behind the target or the target is refused (then red).
All checks and the motion itself happen in the commander; this side only proposes goals.
"""

from __future__ import annotations

import json
import math
import os
import time
from collections import deque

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

# Panel mode: (robot mode, live follow on). "twin" is replaced by the commander's twin_mode.
UI_MODES = {
    "monitor": ("idle", False),
    "plan": ("twin", False),
    "follow": ("twin", True),
    "freedrive": ("freedrive", False),
    "haptic": ("haptic", False),
}
SHOW_GRIPPER = ("plan", "follow")       # modes with a target to drag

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
        self.mode_cli = {m: self.node.create_client(Trigger, f"{ns}/mode/{m}") for m in ("idle", "twin", "freedrive", "haptic")}
        self.gripper_cli = {w: self.node.create_client(Trigger, f"{ns}/gripper/{w}") for w in ("open", "close")}
        self.last_reply, self.reply_time = "", 0.0
        self.log: deque = deque(maxlen=6)   # (clock time, text, warn), newest last
        self._last_message = None

    def _on_joints(self, msg: JointState) -> None:
        pos = dict(zip(msg.name, msg.position))
        if all(j in pos for j in ARM_JOINTS):
            self.q_real = np.array([pos[j] for j in ARM_JOINTS])
            self.q_time = time.monotonic()
        if FINGER_JOINT in pos:
            self.finger_real = float(pos[FINGER_JOINT])

    def _on_status(self, msg: String) -> None:
        self.status, self.status_time = json.loads(msg.data), time.monotonic()
        text = self.status.get("message", "")
        if text and text != self._last_message:
            self._last_message = text
            warn = any(w in text for w in ("FAULT", "refused", "rejected", "FAILED", "not ", "no ", "cannot"))
            self.note(text, warn)

    def _on_plan(self, msg: JointTrajectory) -> None:
        self.plan = msg

    def note(self, text: str, warn: bool = False) -> None:
        """Add a line to the panel's message log (skipping an immediate repeat)."""
        if not self.log or self.log[-1][1] != text:
            self.log.append((time.strftime("%H:%M:%S"), text, warn))

    def reply(self, text: str, warn: bool = False) -> None:
        self.last_reply, self.reply_time = text, time.monotonic()
        self.note(text, warn)

    def spin(self) -> None:
        for _ in range(50):  # drain pending callbacks without blocking the render loop
            self.executor.spin_once(timeout_sec=0.0)

    def connected(self) -> bool:
        return self.status is not None and time.monotonic() - self.status_time < 2.0

    def state(self) -> str:
        return (self.status or {}).get("state", "?") if self.connected() else "offline"

    def mode(self) -> str | None:
        return (self.status or {}).get("mode") if self.connected() else None

    def twin_mode(self) -> str:
        return (self.status or {}).get("twin_mode") or "twin"

    def send_goal(self, goal_id: str, q: np.ndarray, finger: float) -> None:
        msg = JointState(name=list(ARM_JOINTS) + [FINGER_JOINT], position=[float(v) for v in q] + [float(finger)])
        msg.header.frame_id = goal_id
        msg.header.stamp = self.node.get_clock().now().to_msg()
        self.goal_pub.publish(msg)

    def send_follow(self, q: np.ndarray, finger: float) -> None:
        msg = JointState(name=list(ARM_JOINTS) + [FINGER_JOINT], position=[float(v) for v in q] + [float(finger)])
        msg.header.stamp = self.node.get_clock().now().to_msg()
        self.follow_pub.publish(msg)

    def call(self, client, request, label: str, on_done=None) -> None:
        """Call a commander service; on_done(success) runs with the answer. Successes are logged
        through the commander's status message; failures here as well."""
        if not client.service_is_ready():
            self.reply(f"{label}: the robot stack is not reachable", warn=True)
            if on_done is not None:
                on_done(False)
            return

        def done(future):
            res = future.result()
            self.last_reply, self.reply_time = f"{label}: {res.message}", time.monotonic()
            if not res.success:
                self.note(res.message, warn=True)
            if on_done is not None:
                on_done(bool(res.success))

        client.call_async(request).add_done_callback(done)

    def shutdown(self) -> None:
        self.executor.shutdown()
        self.node.destroy_node()


# ---------------------------------------------------------------------------- controller
class TwinCommander:
    """Target, mode logic and the actions behind the panel's buttons (twin.panel draws it)."""

    LAG_SHOW = (0.03, 0.01)     # rad / m: in Follow the target arm shows once the robot lags this much

    def __init__(self, stage, cfg: dict, usd_path: str, world_T_base: np.ndarray, urdf_path: str, q_init: np.ndarray):
        from twin.external_objects import ExternalObjects
        from twin.forces import ForceOverlay
        from twin.haptic import HapticLink
        from twin.panel import Panel
        from twin.scene_objects import SceneObjects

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
        self.haptic = HapticLink(self.link.node)
        self.forces = ForceOverlay(stage, self.link.node, cfg["robot"]["prim_path"], world_T_base, self.model)
        self.external = ExternalObjects(stage, self.link.node, world_T_base, self.link.note)
        self.sim_joints = None           # set by twin_sim: () -> simulated arm joints (7)
        self.sim_targets = None          # set by twin_sim: () -> their drive targets (the mirrored real arm)
        self.sim_state = lambda: "playing"  # set by twin_sim: "playing" | "paused" | "stopped"
        self.contact_mm = 0.0            # TCP distance between the sim arm and the real arm
        self.goal_id, self.goal_count, self.planned_finger = "", 0, None
        self.planning_since = None
        self.preview_start = None
        self.exec_since, self.exec_duration = None, 0.0
        self.synced_once = False
        self.ui_mode = "plan"            # panel mode (UI_MODES); follows the commander's status
        self._mode_requested = 0.0       # when the user last picked a mode
        self._status_seen = False
        self.confirm_until = None        # Execute was clicked once: a second click before this runs it
        self._run_chain = False          # arm -> execute in flight / running: disarm when it ends
        self._run_started = 0.0
        self._used_plan = None
        self._arm_countdown = None       # frames until the follow arm request, after syncing the target
        self._follow_sent = 0.0
        self._path_key = "unset"
        self._visible = {}               # prim path -> shown
        self.arm.set_pose(self.q_target, self.finger_target)
        self.arm.set_hand_visible(False)
        self._target_paths = (c["target_prim"], c["gripper_prim"])

        ctx = omni.usd.get_context()
        for path in (c["target_prim"], c["path_prim"]):
            ctx.set_pickable(path, False)  # only the gripper target is meant to be grabbed
        enable_extension("omni.kit.manipulator.tool.snap")
        self.settings = carb.settings.get_settings()
        self.settings.set(f"/persistent{SNAP}/conformUpAxis", "Z")
        self.settings.set("/app/transform/operation", "move")
        ctx.get_selection().set_selected_prim_paths([c["gripper_prim"]], True)
        project = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        self.objects = SceneObjects(stage, world_T_base, os.path.join(project, "config", "objects.yaml"))
        n = self.objects.load()
        self.panel = Panel(self)
        if n:
            self.link.note(f"loaded {n} scene objects from config/objects.yaml")
        self.set_snap("Snap off")

    # -------------------------------------------------------------- modes
    @property
    def follow_on(self) -> bool:
        return self.ui_mode == "follow"

    def status_ui_mode(self) -> str | None:
        """The panel mode the commander is in, or None while it is offline or switching."""
        st = self.link.status or {}
        if not self.link.connected() or st.get("mode_switching"):
            return None
        mode = st.get("mode")
        if mode in (None, self.link.twin_mode()):  # None: commander without a driver (test / dry run)
            return "follow" if st.get("follow") else "plan"
        if mode == "idle":
            return "monitor"
        return mode if mode in UI_MODES else "monitor"

    def select_mode(self, mode: str) -> None:
        """Panel mode button: switch live follow and the robot mode together."""
        if mode not in UI_MODES or mode == self.ui_mode:
            return
        self.ui_mode, self._mode_requested = mode, time.monotonic()
        self.confirm_until, self._arm_countdown = None, None
        self.preview_start = self.planning_since = None
        robot_mode, follow = UI_MODES[mode]
        if robot_mode == "twin":
            robot_mode = self.link.twin_mode()
        if follow:
            self.sync_to_robot()
        st = self.link.status or {}
        if bool(st.get("follow")) != follow or not self.link.connected():
            self.link.call(self.link.follow_cli, SetBool.Request(data=follow), "live follow")
        if st.get("mode") is not None and st.get("mode") != robot_mode:
            self.link.call(self.link.mode_cli.get(robot_mode, self.link.mode_cli["twin"]), Trigger.Request(), f"mode {mode}")

    def _reconcile_mode(self) -> None:
        """Adopt the commander's mode when it differs for a while (switched elsewhere, or refused)."""
        actual = self.status_ui_mode()
        if actual is None:
            return
        if not self._status_seen:
            self._status_seen = True
            self.ui_mode = actual
        elif actual != self.ui_mode and time.monotonic() - self._mode_requested > 4.0:
            self.ui_mode = actual
            self.confirm_until, self._arm_countdown = None, None

    # -------------------------------------------------------------- actions
    def sync_to_robot(self) -> None:
        if self.link.q_real is None:
            self.link.reply("no real robot joint states yet")
            return
        self.set_joints(self.link.q_real)
        if self.link.finger_real is not None:
            self.set_gripper(self.link.finger_real)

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
        if self.ui_mode != "plan":
            return
        self.goal_count += 1
        self.goal_id = f"twin-{int(time.time())}-{self.goal_count}"
        self.planned_finger = self.finger_target
        self.planning_since = time.monotonic()
        self.confirm_until = None
        self.link.send_goal(self.goal_id, self.q_target, self.finger_target)

    def preview(self) -> None:
        if self.ui_mode == "plan" and self._accepted_plan() is not None:
            self.preview_start = time.monotonic()

    def execute_reason(self) -> str:
        """Why Execute cannot run now ("" if it can)."""
        state = self.link.state()
        if state == "offline":
            return "The robot stack is not running"
        if state == "executing" or self._run_chain:
            return "Executing"
        if self.status_ui_mode() not in (None, "plan"):
            return "Switching mode"
        if self._accepted_plan() is None:
            return "Plan the current target first"
        return ""

    def execute(self) -> None:
        """Execute button: the first click asks for confirmation, a second one within 3 s runs
        the plan (arm, then execute; the commander checks everything again)."""
        why = self.execute_reason()
        if why:
            self.link.reply(f"Execute: {why.lower()}")
            self.confirm_until = None
            return
        now = time.monotonic()
        if self.confirm_until is None or now > self.confirm_until:
            self.confirm_until = now + 3.0
            return
        self.confirm_until = None
        self.preview_start = None
        self._used_plan = self.goal_id  # a plan runs once (the commander also refuses a second run)
        self._run_chain, self._run_started = True, now

        def armed(ok: bool) -> None:
            if ok:
                self.link.call(self.link.exec_cli, Trigger.Request(), "execute", on_done=executed)
            else:
                self._run_chain = False

        def executed(ok: bool) -> None:
            if not ok or (self.link.status or {}).get("dry_run"):
                self._end_run()  # refused, or a dry run (nothing will execute)

        self.link.call(self.link.arm_cli, SetBool.Request(data=True), "arm", on_done=armed)

    def _end_run(self) -> None:
        """A Plan-mode run is over: disarm (arming is implicit in Execute)."""
        self._run_chain = False
        if self.link.state() == "armed":
            self.link.call(self.link.arm_cli, SetBool.Request(data=False), "disarm")

    def start_following(self, start: bool) -> None:
        """Follow mode: start (put the target on the robot, stream it, then arm) or pause (brake)."""
        if self.ui_mode != "follow":
            return
        if start:
            self.sync_to_robot()
            self._arm_countdown = 6  # stream the synced target a few frames first: arming checks it
            return
        self._arm_countdown = None
        self.link.call(self.link.arm_cli, SetBool.Request(data=False), "pause")

    def gripper_cmd(self, close: bool) -> None:
        self.link.call(self.link.gripper_cli["close" if close else "open"], Trigger.Request(), "gripper")

    # -------------------------------------------------------------- scene objects
    def add_object(self, shape: str, fixed: bool) -> None:
        path = self.objects.add(shape, fixed)
        omni.usd.get_context().get_selection().set_selected_prim_paths([path], True)  # ready to move (W)
        self.link.note(f"added {path.rsplit('/', 1)[-1]} ({'fixed' if fixed else 'movable'})")

    def delete_selected_objects(self) -> None:
        sel = omni.usd.get_context().get_selection().get_selected_prim_paths()
        n = self.objects.delete(sel)
        self.link.note(f"deleted {n} object(s)" if n else "select objects under /World/objects to delete them")

    def delete_all_objects(self) -> None:
        self.link.note(f"deleted {self.objects.delete_all()} object(s)")

    def save_objects(self) -> None:
        n = self.objects.save()
        self.link.note(f"saved {n} objects to config/objects.yaml (loaded at startup)")

    def stop(self) -> None:
        self._arm_countdown, self.confirm_until = None, None
        self._mode_requested = 0.0  # Stop may switch the robot to idle: show it at once
        self.link.call(self.link.stop_cli, Trigger.Request(), "STOP")

    # -------------------------------------------------------------- per frame
    def update(self) -> None:
        self.link.spin()
        self.external.update()
        self._reconcile_mode()
        if not self.synced_once and self.link.q_real is not None:
            self.synced_once = True
            self.sync_to_robot()
        g = self.gripper.world()
        if not np.allclose(g, self._gripper_seen, atol=1e-6):
            self._gripper_seen = g  # dragged or snapped: follow by IK
            q, ep, er = self.model.ik(self.base_T_world @ g @ FLIP, self.q_target, margin=0.02)
            self.q_target, self.ik_error = q, (ep, er)
        self._update_follow()
        self._update_haptic()
        # what the robot pushes back with (spring only): contact disk size and colour, the panel's slider
        self.forces.push = self.haptic.spring_torque() if self.ui_mode == "haptic" else 0.0
        self.forces.update(self.link.q_real if time.monotonic() - self.link.q_time < 0.5 else None,
                           self.ui_mode == "haptic")
        plan = self._accepted_plan() if self.ui_mode == "plan" else None
        if self.planning_since is not None:
            last = (self.link.status or {}).get("last_plan") or {}
            if last.get("id") == self.goal_id or time.monotonic() - self.planning_since > 10.0:
                self.planning_since = None
        if self.confirm_until is not None and time.monotonic() > self.confirm_until:
            self.confirm_until = None
        self._update_preview(plan)
        self._update_execution()
        self._update_visibility()
        self._update_path(plan)
        self.panel.refresh(plan)

    def lag(self) -> tuple[float, float] | None:
        """(joint, TCP) distance between the target and the real robot."""
        if self.link.q_real is None:
            return None
        dq = float(np.max(np.abs(self.q_target - self.link.q_real)))
        dx = float(np.linalg.norm(self.model.tcp(self.q_target)[:3, 3] - self.model.tcp(self.link.q_real)[:3, 3]))
        return dq, dx

    def blocked(self) -> str:
        st = self.link.status or {}
        return (st.get("follow_blocked") or "") if self.follow_on and self.link.state() == "following" else ""

    def _update_follow(self) -> None:
        now = time.monotonic()
        if self.follow_on and now - self._follow_sent >= 1.0 / 30.0:
            self._follow_sent = now  # the live target, 30 Hz (the commander brakes if it stops)
            self.link.send_follow(self.q_target, self.finger_target)
        if self._arm_countdown is not None:
            self._arm_countdown -= 1
            if self._arm_countdown <= 0:
                self._arm_countdown = None
                self.link.call(self.link.arm_cli, SetBool.Request(data=True), "start following")
        self._set_tint((0.9, 0.1, 0.1) if self.blocked() else self.color)

    def haptic_error(self) -> np.ndarray | None:
        """Simulated arm - real arm (rad): ~0 while free, the depth into an object while blocked.

        The real arm is the drive target the mirror set from the robot's joint states, so the
        network lag and the frame timing cancel; only the drives' small tracking error remains."""
        if self.sim_joints is None or self.link.q_real is None or time.monotonic() - self.link.q_time > 0.5:
            return None
        if self.sim_state() != "playing":
            return None  # no physics: send nothing, the robot's spring fades out
        q_sim = self.sim_joints()
        if q_sim is None:
            return None
        target = self.sim_targets() if self.sim_targets is not None else None
        if target is None or not np.all(np.isfinite(target)):
            target = self.link.q_real
        return np.asarray(q_sim, float) - np.asarray(target, float)

    def _update_haptic(self) -> None:
        if self.ui_mode != "haptic":
            return
        e = self.haptic_error()
        if e is None:
            self.haptic.error = None  # nothing sent: the panel shows why, the robot's spring fades out
            return
        self.haptic.send(e)
        q_sim = np.asarray(self.sim_joints(), float)
        self.contact_mm = 1000.0 * float(np.linalg.norm(self.model.tcp(q_sim)[:3, 3] - self.model.tcp(q_sim - e)[:3, 3]))

    def set_stiffness(self, scale: float) -> None:
        self.haptic.set_scale(scale)

    def _update_visibility(self) -> None:
        """Which targets make sense in this mode (see the module docstring)."""
        handle = self.ui_mode in SHOW_GRIPPER
        arm = self.ui_mode == "plan"
        if self.ui_mode == "follow":
            lag = self.lag()
            arm = bool(self.blocked()) or (lag is not None and (lag[0] > self.LAG_SHOW[0] or lag[1] > self.LAG_SHOW[1]))
        was = self._visible.get(self._target_paths[1])
        if handle and was is False:
            self.sync_to_robot()  # the target comes back on the arm, wherever it was moved meanwhile
        if handle != was and was is not None:
            # a hidden but selected gripper target would still show its move gizmo
            sel = omni.usd.get_context().get_selection()
            paths = [p for p in sel.get_selected_prim_paths() if p != self._target_paths[1]]
            sel.set_selected_prim_paths(paths + [self._target_paths[1]] if handle else paths, True)
        self._show(self._target_paths[1], handle)
        self._show(self._target_paths[0], arm)

    def _show(self, path: str, visible: bool) -> None:
        if self._visible.get(path) == visible:
            return
        self._visible[path] = visible
        img = UsdGeom.Imageable(self.stage.GetPrimAtPath(path))
        img.MakeVisible() if visible else img.MakeInvisible()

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
                if self.panel.loop_model.as_bool:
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
        state = self.link.state()
        executing = state == "executing"
        if executing and self.exec_since is None:
            self.exec_since = time.monotonic()
            self.exec_duration = float(((self.link.status or {}).get("last_plan") or {}).get("duration") or 0.0)
        elif not executing and self.exec_since is not None:
            self.exec_since = None
            if self._run_chain:
                self._end_run()
        elif self._run_chain and not executing and time.monotonic() - self._run_started > 5.0:
            self._end_run()  # never started (stopped, or an answer was lost)

    def _accepted_plan(self) -> JointTrajectory | None:
        p = self.link.plan
        if p is None or p.header.frame_id != self.goal_id or self.goal_id == self._used_plan:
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
        """Green TCP path of the accepted plan: shown only in Plan mode while that plan is valid.
        Without a plan the prim is only hidden: RTX keeps drawing a curve emptied while visible."""
        key = None if plan is None else plan.header.frame_id
        self._show(self.path.GetPath().pathString, plan is not None)
        if plan is None or self._path_key == key:
            return
        self._path_key = key
        pts = [self.world_T_base @ self.model.tcp(np.array(p.positions)) for p in plan.points]
        start = self.world_T_base @ self.model.tcp(self.link.q_real) if self.link.q_real is not None else pts[0]
        xyz = [start[:3, 3]] + [t[:3, 3] for t in pts]
        self.path.CreatePointsAttr(Vt.Vec3fArray([Gf.Vec3f(*map(float, p)) for p in xyz]))
        self.path.CreateCurveVertexCountsAttr(Vt.IntArray([len(xyz)]))
        self.path.CreateDisplayColorAttr([Gf.Vec3f(0.1, 0.85, 0.2)])

    def shutdown(self) -> None:
        self.set_snap("Snap off")
        self.link.shutdown()

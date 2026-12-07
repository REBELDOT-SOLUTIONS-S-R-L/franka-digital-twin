"""Franka Research 3 digital twin: Isaac Sim scene with the ROS 2 bridge enabled.

Scene: floor, white 74 x 74 cm table (75 cm high), FR3 + Franka Hand bolted on top, and a second
table in front of it (config/twin.yaml table.front).
ROS 2 (all under the `ros2.namespace`, default /isaac, so it never touches the real
robot's topics):
  /isaac/joint_states   sensor_msgs/JointState  out  simulated joint positions/velocities/efforts
  /isaac/joint_command  sensor_msgs/JointState  in   position (or velocity/effort) targets by joint name
  /isaac/tf             tf2_msgs/TFMessage      out  World -> base -> fr3_link0 ... fr3_hand_tcp
  /clock                rosgraph_msgs/Clock     out  simulation time

Launch through ./run.sh, which sets up the ROS 2 environment before Kit starts.
"""

import argparse
import math
import os
import sys
import time

PROJECT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, PROJECT_DIR)

from isaacsim import SimulationApp  # noqa: E402

parser = argparse.ArgumentParser(description="FR3 digital twin simulation")
parser.add_argument("--config", default=None, help="path to twin.yaml (default: config/twin.yaml)")
parser.add_argument("--duration", type=float, default=0.0, help="exit after this many seconds of sim time (0 = run until closed)")
parser.add_argument("--headless", action="store_true", help="no window")
parser.add_argument("--screenshot", default=None, help="save a viewport PNG after ~2 s of sim time, then keep running")
parser.add_argument(
    "--livestream", type=int, choices=(0, 1, 2), default=0,
    help="WebRTC streaming: 1 = reachable at $PUBLIC_IP (Isaac Sim WebRTC Streaming Client), 2 = private/local network",
)
parser.add_argument("--xr", action="store_true",
                    help="AR view in a headset through the CloudXR runtime (./run.sh xr-runtime, then ./run.sh xr)")
args = parser.parse_args()
if args.xr and args.livestream:
    sys.exit("--xr and --livestream both need port 49100 (CloudXR / WebRTC): use one.")

if not os.environ.get("ROS_DISTRO"):
    sys.exit("ROS 2 environment not set. Start the twin with ./run.sh (it configures Isaac Sim's bundled Jazzy libraries).")

# Plain Isaac Sim app (not Isaac Lab's AppLauncher: its headless experience does not
# register the OmniGraph USD schema, which the ROS 2 bridge graph needs).
extra_args = []
if args.livestream:
    if args.livestream == 1:
        extra_args += [f"--/app/livestream/publicEndpointAddress={os.environ.get('PUBLIC_IP', '127.0.0.1')}",
                       "--/app/livestream/port=49100"]
    extra_args += ["--enable", "omni.services.livestream.nvcf"]
if args.xr:
    if not os.environ.get("XR_RUNTIME_JSON"):
        sys.exit("XR_RUNTIME_JSON is not set: start the CloudXR runtime (./run.sh xr-runtime) and launch with ./run.sh xr.")
    # read at startup; GL interop lets Kit's OpenXR swapchain render without a window
    extra_args += ["--/app/xr/enabled=true", "--/renderer/gpuEnumeration/glInterop/enabled=true",
                   # load textures whole: streaming keeps the headset panel's text at an unreadable low mip
                   "--/rtx-transient/resourcemanager/enableTextureStreaming=false"]
app_config = {"headless": args.headless or bool(args.livestream), "width": 1600, "height": 900, "extra_args": extra_args}
if args.livestream:
    # Streaming needs a headless app, and SimulationApp hides the whole Isaac Sim UI
    # (menus, Stage, Property panels) when headless unless told otherwise.
    app_config.update({"hide_ui": False, "window_width": 1920, "window_height": 1080})
simulation_app = SimulationApp(app_config)
if args.livestream:
    simulation_app.set_setting("/app/window/drawMouse", True)

import carb  # noqa: E402
import numpy as np  # noqa: E402
from isaacsim.core.utils.extensions import enable_extension  # noqa: E402

# --------------------------------------------------------------------------- ROS 2
# Enabling the bridge also loads OmniGraph and isaacsim.core.nodes.
enable_extension("isaacsim.ros2.bridge")
simulation_app.update()
if not simulation_app.app.get_extension_manager().is_extension_enabled("isaacsim.ros2.bridge"):
    sys.exit("isaacsim.ros2.bridge failed to load; see the Kit log above.")

if not args.headless:
    # Physics authoring UI (Add > Physics > Collider / Rigid Body, physics property panels):
    # part of the full Isaac Sim app, not of the Python experience SimulationApp starts.
    enable_extension("omni.physx.bundle")
    simulation_app.update()

if args.xr:
    from twin.ar import enable_xr  # noqa: E402

    enable_xr(simulation_app)

import omni.graph.core as og  # noqa: E402
from isaacsim.core.api import World  # noqa: E402
from isaacsim.core.api.objects import FixedCuboid, GroundPlane  # noqa: E402
from isaacsim.core.prims import SingleArticulation  # noqa: E402
from isaacsim.core.utils.stage import add_reference_to_stage  # noqa: E402
from isaacsim.core.utils.types import ArticulationAction  # noqa: E402
from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics  # noqa: E402

from twin.config import load_config  # noqa: E402

cfg = load_config(args.config)

# --------------------------------------------------------------------------- World
world = World(
    stage_units_in_meters=1.0,
    physics_dt=cfg["physics"]["dt"],
    rendering_dt=cfg["physics"]["rendering_dt"],
)
stage = world.stage
UsdGeom.Xform.Define(stage, "/World")
stage.SetDefaultPrim(stage.GetPrimAtPath("/World"))

GroundPlane(prim_path="/World/ground", size=20.0, color=np.array([0.35, 0.35, 0.37]))

dome = UsdLux.DomeLight.Define(stage, "/World/lights/dome")
dome.CreateIntensityAttr(800.0)
sun = UsdLux.DistantLight.Define(stage, "/World/lights/key")
sun.CreateIntensityAttr(2500.0)
sun.CreateAngleAttr(1.0)
UsdGeom.Xformable(sun).AddRotateXYZOp().Set(Gf.Vec3f(-45.0, 0.0, -30.0))

# --------------------------------------------------------------------------- Table
t = cfg["table"]
tx, ty = t["position_xy"]
top_z = t["height"]
white = np.array(t["color"])
UsdGeom.Xform.Define(stage, "/World/table")


def build_table(path: str, cx: float, cy: float, size_x: float, size_y: float) -> None:
    """Top + four square legs, same height and look as the robot's table."""
    FixedCuboid(
        prim_path=f"{path}/top",
        name=path.replace("/", "_") + "_top",
        position=np.array([cx, cy, top_z - t["top_thickness"] / 2.0]),
        scale=np.array([size_x, size_y, t["top_thickness"]]),
        color=white,
    )
    leg_h = top_z - t["top_thickness"]
    off_x = size_x / 2.0 - t["leg_inset"] - t["leg_size"] / 2.0
    off_y = size_y / 2.0 - t["leg_inset"] - t["leg_size"] / 2.0
    for i, (sx, sy) in enumerate([(1, 1), (1, -1), (-1, 1), (-1, -1)]):
        FixedCuboid(
            prim_path=f"{path}/leg_{i}",
            name=path.replace("/", "_") + f"_leg_{i}",
            position=np.array([cx + sx * off_x, cy + sy * off_y, leg_h / 2.0]),
            scale=np.array([t["leg_size"], t["leg_size"], leg_h]),
            color=white,
        )


build_table("/World/table", tx, ty, t["size_x"], t["size_y"])
if t.get("front"):  # second table in front of the robot, touching this one's front edge
    ft = t["front"]
    UsdGeom.Xform.Define(stage, "/World/table/front")
    build_table("/World/table/front", tx + (t["size_x"] + ft["size_x"]) / 2.0, ty + ft.get("offset_y", 0.0), ft["size_x"], ft["size_y"])

# --------------------------------------------------------------------------- Robot
r = cfg["robot"]
robot_path = r["prim_path"]
if not os.path.exists(r["usd"]):
    sys.exit(f"Robot USD not found: {r['usd']}. Run ./run.sh build-robot first.")
add_reference_to_stage(usd_path=r["usd"], prim_path=robot_path)

base_pos = Gf.Vec3d(tx + r["base_offset_xy"][0], ty + r["base_offset_xy"][1], top_z)
base_rot = Gf.Rotation(Gf.Vec3d(0, 0, 1), math.degrees(r["base_yaw"])).GetQuat()
xf = UsdGeom.Xformable(stage.GetPrimAtPath(robot_path))
xf.ClearXformOpOrder()
xf.AddTranslateOp().Set(base_pos)
xf.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Quatd(base_rot))

for prim in Usd.PrimRange(stage.GetPrimAtPath(robot_path)):
    # The fixed root joint anchors `base` to the world; its world-side frame is
    # authored in world coordinates, so it must follow the robot's placement.
    if prim.IsA(UsdPhysics.FixedJoint) and not UsdPhysics.Joint(prim).GetBody0Rel().GetTargets():
        j = UsdPhysics.Joint(prim)
        j.CreateLocalPos0Attr().Set(Gf.Vec3f(base_pos))
        j.CreateLocalRot0Attr().Set(Gf.Quatf(base_rot))
        j.CreateLocalPos1Attr().Set(Gf.Vec3f(0.0))
        j.CreateLocalRot1Attr().Set(Gf.Quatf(1.0))
    if r["disable_gravity"] and prim.HasAPI(UsdPhysics.RigidBodyAPI):
        PhysxSchema.PhysxRigidBodyAPI.Apply(prim).CreateDisableGravityAttr().Set(True)

# The Forces overlay tints each link with a material bound on the link prim. The renderer ignores
# bindings above an instance, so the visual meshes are de-instanced (collisions stay instanced).
for prim in list(Usd.PrimRange(stage.GetPrimAtPath(robot_path))):
    if prim.IsInstanceable() and prim.GetName() == "visuals":
        prim.SetInstanceable(False)

# The arm collides with scene objects (haptic mode), not with the table: the real table already
# stops the real arm, and a sim contact there would only make the mirror diverge.
table_parts = [p.GetPath() for p in Usd.PrimRange(stage.GetPrimAtPath("/World/table")) if p.HasAPI(UsdPhysics.CollisionAPI)]
for prim in Usd.PrimRange(stage.GetPrimAtPath(robot_path)):
    if prim.HasAPI(UsdPhysics.RigidBodyAPI):
        rel = UsdPhysics.FilteredPairsAPI.Apply(prim).CreateFilteredPairsRel()
        for part in table_parts:
            rel.AddTarget(part)
        # contact reports for the Forces overlay (simulated contacts in Haptic)
        PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr().Set(0.0)

# OmniGraph nodes need the prim carrying ArticulationRootAPI (the URDF importer puts
# it on the fixed root joint, /World/fr3/root_joint), not the robot's top Xform.
art_root = next(
    str(p.GetPath()) for p in Usd.PrimRange(stage.GetPrimAtPath(robot_path)) if p.HasAPI(UsdPhysics.ArticulationRootAPI)
)
robot = world.scene.add(SingleArticulation(prim_path=art_root, name="fr3"))


# --------------------------------------------------------------------------- ROS 2 graph
def build_ros_graph() -> None:
    ros = cfg["ros2"]
    ns = ros["namespace"]
    topics = ros["topics"]
    keys = og.Controller.Keys
    nodes = [
        ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
        ("Context", "isaacsim.ros2.bridge.ROS2Context"),
        ("ReadSimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
        ("PublishJointState", "isaacsim.ros2.bridge.ROS2PublishJointState"),
        ("SubscribeJointCommand", "isaacsim.ros2.bridge.ROS2SubscribeJointState"),
        ("ArticulationController", "isaacsim.core.nodes.IsaacArticulationController"),
        ("PublishTF", "isaacsim.ros2.bridge.ROS2PublishTransformTree"),
    ]
    connect = [
        ("OnPlaybackTick.outputs:tick", "PublishJointState.inputs:execIn"),
        ("OnPlaybackTick.outputs:tick", "SubscribeJointCommand.inputs:execIn"),
        ("OnPlaybackTick.outputs:tick", "PublishTF.inputs:execIn"),
        ("Context.outputs:context", "PublishJointState.inputs:context"),
        ("Context.outputs:context", "SubscribeJointCommand.inputs:context"),
        ("Context.outputs:context", "PublishTF.inputs:context"),
        ("ReadSimTime.outputs:simulationTime", "PublishJointState.inputs:timeStamp"),
        ("ReadSimTime.outputs:simulationTime", "PublishTF.inputs:timeStamp"),
        ("SubscribeJointCommand.outputs:execOut", "ArticulationController.inputs:execIn"),
        ("SubscribeJointCommand.outputs:jointNames", "ArticulationController.inputs:jointNames"),
        ("SubscribeJointCommand.outputs:positionCommand", "ArticulationController.inputs:positionCommand"),
        ("SubscribeJointCommand.outputs:velocityCommand", "ArticulationController.inputs:velocityCommand"),
        ("SubscribeJointCommand.outputs:effortCommand", "ArticulationController.inputs:effortCommand"),
    ]
    values = [
        ("Context.inputs:useDomainIDEnvVar", True),  # ROS_DOMAIN_ID from run.sh
        ("PublishJointState.inputs:nodeNamespace", ns),
        ("PublishJointState.inputs:topicName", topics["joint_states"]),
        ("PublishJointState.inputs:targetPrim", [Sdf.Path(art_root)]),
        ("SubscribeJointCommand.inputs:nodeNamespace", ns),
        ("SubscribeJointCommand.inputs:topicName", topics["joint_command"]),
        ("ArticulationController.inputs:targetPrim", [Sdf.Path(art_root)]),
        ("PublishTF.inputs:nodeNamespace", ns),
        ("PublishTF.inputs:topicName", topics["tf"]),
        ("PublishTF.inputs:parentPrim", [Sdf.Path("/World")]),
        ("PublishTF.inputs:targetPrims", [Sdf.Path(art_root)]),  # all links
    ]
    if ros["publish_clock"]:
        nodes.append(("PublishClock", "isaacsim.ros2.bridge.ROS2PublishClock"))
        connect += [
            ("OnPlaybackTick.outputs:tick", "PublishClock.inputs:execIn"),
            ("Context.outputs:context", "PublishClock.inputs:context"),
            ("ReadSimTime.outputs:simulationTime", "PublishClock.inputs:timeStamp"),
        ]
        values.append(("PublishClock.inputs:topicName", "/clock"))
    mirror = ros.get("mirror", {})
    for i, topic in enumerate(mirror.get("topics", []) if mirror.get("enabled") else []):
        # Real robot joint states -> sim joint targets, one subscriber per source topic.
        # Effort is deliberately not connected: it carries measured torques, which must
        # not be applied as forces.
        sub, ctl = f"SubscribeRealJointStates{i}", f"MirrorController{i}"
        nodes += [
            (sub, "isaacsim.ros2.bridge.ROS2SubscribeJointState"),
            (ctl, "isaacsim.core.nodes.IsaacArticulationController"),
        ]
        connect += [
            ("OnPlaybackTick.outputs:tick", f"{sub}.inputs:execIn"),
            ("Context.outputs:context", f"{sub}.inputs:context"),
            (f"{sub}.outputs:execOut", f"{ctl}.inputs:execIn"),
            (f"{sub}.outputs:jointNames", f"{ctl}.inputs:jointNames"),
            (f"{sub}.outputs:positionCommand", f"{ctl}.inputs:positionCommand"),
            (f"{sub}.outputs:velocityCommand", f"{ctl}.inputs:velocityCommand"),
        ]
        values += [
            (f"{sub}.inputs:topicName", topic),
            # The robot publishes faster (100+ Hz) than the sim ticks (60 Hz): keep only the
            # newest message, otherwise a full queue replays ~10 messages (~100 ms) of old state.
            (f"{sub}.inputs:queueSize", 1),
            (f"{ctl}.inputs:targetPrim", [Sdf.Path(art_root)]),
        ]
    og.Controller.edit(
        {"graph_path": "/World/ROS2", "evaluator_name": "execution"},
        {keys.CREATE_NODES: nodes, keys.CONNECT: connect, keys.SET_VALUES: values},
    )


build_ros_graph()

# --------------------------------------------------------------------------- Commander (target arm + panel)
commander = None
if cfg.get("commander", {}).get("enabled"):
    sys.path.insert(0, os.path.join(PROJECT_DIR, "robot_side", "fr3_twin_commander"))
    from twin.commander_ui import TwinCommander  # noqa: E402  (needs rclpy, loaded by the ROS 2 bridge)

    world_T_base = np.eye(4)
    world_T_base[:3, :3] = np.array(Gf.Matrix3d(Gf.Rotation(base_rot))).T
    world_T_base[:3, 3] = np.array(base_pos)
    q_init = np.array([r["initial_joint_positions"][f"fr3_joint{i}"] for i in range(1, 8)])
    commander = TwinCommander(stage, cfg, r["usd"], world_T_base,
                              os.path.join(PROJECT_DIR, "robot_side", "fr3_twin_commander", "urdf", "fr3.urdf"), q_init)

# --------------------------------------------------------------------------- Start
world.reset()
names = list(robot.dof_names)
q0 = np.zeros(len(names))
for i, name in enumerate(names):
    key = "fr3_finger_joint1" if name == "fr3_finger_joint2" else name
    q0[i] = r["initial_joint_positions"].get(key, 0.0)
robot.set_joint_positions(q0)
robot.set_joint_velocities(np.zeros(len(names)))
robot.apply_action(ArticulationAction(joint_positions=q0))
arm_index = [names.index(f"fr3_joint{i}") for i in range(1, 8)]


def sim_joints():
    """The simulated (mirrored) arm's joints, or None while its physics handle is invalid."""
    q = robot.get_joint_positions()
    return None if q is None else np.asarray(q)[arm_index]


def sim_targets():
    """Where the arm's drives are told to go: the real arm, as the mirror last received it."""
    action = robot.get_applied_action()
    return None if action is None or action.joint_positions is None else np.asarray(action.joint_positions)[arm_index]


if commander is not None:
    commander.sim_joints, commander.sim_targets = sim_joints, sim_targets
    commander.forces.physics_dt = world.get_physics_dt()
    commander.sim_state = lambda: "playing" if world.is_playing() else ("paused" if world.is_stopped() is False else "stopped")

from isaacsim.core.utils.viewports import set_camera_view  # noqa: E402

set_camera_view(eye=[1.9, 1.5, 1.75], target=[0.1, 0.0, 1.0], camera_prim_path="/OmniverseKit_Persp")

ros = cfg["ros2"]
ns = "/" + ros["namespace"].strip("/")
print(
    "[twin] FR3 digital twin running\n"
    f"[twin]   table {t['size_x']}x{t['size_y']} m, top at z={top_z} m; robot base at {tuple(round(v, 3) for v in base_pos)}\n"
    f"[twin]   joints: {names}\n"
    f"[twin]   ROS 2 {os.environ.get('ROS_DISTRO')} | domain {os.environ.get('ROS_DOMAIN_ID')} | "
    f"{os.environ.get('RMW_IMPLEMENTATION')} | discovery {os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE')}\n"
    f"[twin]   pub  {ns}/{ros['topics']['joint_states']}, {ns}/{ros['topics']['tf']}"
    f"{', /clock' if ros['publish_clock'] else ''}\n"
    f"[twin]   sub  {ns}/{ros['topics']['joint_command']}"
    + (f", {', '.join(ros['mirror']['topics'])} (mirror of the real robot)" if ros.get("mirror", {}).get("enabled") else ""),
    flush=True,
)

# A twin must run in real time (headless Kit otherwise steps as fast as it can):
# sleep whenever simulation time gets ahead of wall-clock time.
selftest = None
if commander is not None and os.environ.get("TWIN_COMMANDER_SELFTEST"):
    from twin.commander_selftest import SelfTest  # noqa: E402

    selftest = SelfTest(commander)

ar = None
if args.xr:
    from twin.ar import ArView  # noqa: E402

    ar = ArView(stage, cfg, pivot=np.array(base_pos), objects=commander.objects if commander is not None else None,
                commander=commander)

world.play()
wall0, sim0 = time.monotonic(), world.current_time
import traceback  # noqa: E402

update_errors = set()
while simulation_app.is_running():
    world.step(render=True)
    # The timeline's Stop button destroys the articulation's physics handle, and Play does not
    # restore it: re-initialize, or reading the simulated arm returns None.
    if world.is_playing() and not robot._articulation_view.is_physics_handle_valid():
        robot.initialize()
        print("[twin] simulation restarted: robot physics handle re-initialized", flush=True)
    if commander is not None:
        try:
            commander.update()
        except Exception as e:  # a panel bug must not take the twin down; log each kind once
            key = (type(e).__name__, str(e))
            if key not in update_errors:
                update_errors.add(key)
                carb.log_error("[twin] panel update failed:\n" + traceback.format_exc())
        if selftest is not None:
            selftest.step()
    if ar is not None:
        try:
            ar.update()
        except Exception as e:
            key = (type(e).__name__, str(e))
            if key not in update_errors:
                update_errors.add(key)
                carb.log_error("[twin] AR update failed:\n" + traceback.format_exc())
    ahead = (world.current_time - sim0) - (time.monotonic() - wall0)
    if ahead > 0:
        time.sleep(ahead)
    elif ahead < -0.1:  # fell behind (e.g. a slow frame): re-anchor instead of sprinting to catch up
        wall0, sim0 = time.monotonic(), world.current_time
    if args.screenshot and world.current_time >= 2.0:
        from omni.kit.viewport.utility import capture_viewport_to_file, get_active_viewport

        capture_viewport_to_file(get_active_viewport(), os.path.abspath(args.screenshot))
        print(f"[twin] screenshot -> {args.screenshot}", flush=True)
        args.screenshot = None
    if os.environ.get("TWIN_UI_SCREENSHOT") and world.current_time >= 8.0:
        # Whole app window, UI included (only drawn when the UI is shown, e.g. --livestream).
        import omni.renderer_capture

        omni.renderer_capture.acquire_renderer_capture_interface().capture_next_frame_swapchain(
            os.path.abspath(os.environ.pop("TWIN_UI_SCREENSHOT")))
    if args.duration and world.current_time >= args.duration:
        break
    if selftest is not None and selftest.finished:
        break

q = robot.get_joint_positions()
print("[twin] final joint positions:", {n: round(float(v), 4) for n, v in zip(names, q)}, flush=True)
if commander is not None:
    commander.shutdown()
if ar is not None:
    ar.close()
carb.log_info("twin_sim exiting")
simulation_app.close()

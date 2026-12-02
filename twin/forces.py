"""Forces overlay on the mirrored arm (the panel's "Forces" section).

Two views of the real robot, available in every mode:
  External force  each link i is coloured by joint i's estimated external torque (tau_ext_hat_filtered),
                  and an arrow at the gripper shows the external force there (O_F_ext_hat_K, base frame).
                  Franka measures torque per joint, not where on the arm a push lands: a push on link 5
                  shows on joints 1-5, so the colours tell how much each joint feels, not the exact spot.
  Joint load      each link i is coloured by |measured torque of joint i| / its torque limit.
Haptic mode adds the simulated contacts: a spot at every point where the simulated arm touches a
scene object, sized and coloured by the contact force, with a short line along the contact normal.

Real data comes from franka_robot_state_broadcaster (fr3_twin_bringup sets its convenience topics to
50 Hz). Links are tinted with one material per link bound with strongerThanDescendants on the link
prim; turning the overlay off removes those bindings and the arm's own materials show again.
"""

from __future__ import annotations

import time

import numpy as np
from geometry_msgs.msg import WrenchStamped
from pxr import Gf, PhysicsSchemaTools, Sdf, UsdGeom, UsdShade
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState

from fr3_twin_commander.kinematics import ARM_JOINTS

BROADCASTER = "/franka_robot_state_broadcaster"
JOINT_LIMIT = np.array([87.0, 87.0, 87.0, 87.0, 12.0, 12.0, 12.0])  # N*m, FR3 torque limits
EXT_FULL = np.array([15.0, 15.0, 15.0, 15.0, 5.0, 5.0, 3.0])        # N*m external torque shown fully red
EXT_NOISE = 0.5        # N*m: smaller external torques are shown as none (estimate noise)
FORCE_FULL = 30.0      # N: gripper external force shown fully red; also the arrow scale reference
FORCE_MIN = 2.0        # N: no gripper arrow below this
ARROW_PER_N = 0.01     # m of arrow per N
ARROW_MAX = 0.30       # m
CONTACT_FULL = 200.0   # N: simulated contact force shown fully red (the sim arm's drives push hard)
KINDS = ("External force", "Joint load")
ARM_LINKS = [f"fr3_link{i}" for i in range(1, 8)]              # link i <- joint i
HAND_LINKS = ["fr3_link8", "fr3_hand", "fr3_leftfinger", "fr3_rightfinger"]
NEUTRAL = (0.80, 0.82, 0.86)
STOPS = [(0.0, (0.15, 0.40, 0.95)), (0.5, (1.0, 0.85, 0.10)), (1.0, (0.90, 0.10, 0.05))]


def colormap(v: float) -> tuple:
    """0 -> blue, 0.5 -> yellow, 1 -> red."""
    v = float(np.clip(v, 0.0, 1.0))
    for (a, ca), (b, cb) in zip(STOPS, STOPS[1:]):
        if v <= b:
            t = (v - a) / (b - a)
            return tuple(float(x + (y - x) * t) for x, y in zip(ca, cb))
    return STOPS[-1][1]


class ForceOverlay:
    def __init__(self, stage, node, robot_path: str, world_T_base: np.ndarray, model, looks: str = "/World/Looks/forces"):
        self.stage, self.robot_path, self.world_T_base, self.model = stage, robot_path, world_T_base, model
        self.enabled, self.kind, self.contacts_enabled = False, KINDS[0], True
        self.physics_dt = 1.0 / 240.0
        latest = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.ext = self.load = self.wrench = None
        self.ext_time = self.load_time = self.wrench_time = 0.0
        node.create_subscription(JointState, f"{BROADCASTER}/external_joint_torques", self._on_ext, latest)
        node.create_subscription(JointState, f"{BROADCASTER}/measured_joint_states", self._on_load, latest)
        node.create_subscription(WrenchStamped, f"{BROADCASTER}/external_wrench_in_base_frame", self._on_wrench, latest)
        # one material per link
        self.materials, self.shaders, self.colors = {}, {}, {}
        UsdGeom.Scope.Define(stage, looks)
        for link in ARM_LINKS + HAND_LINKS:
            mat = UsdShade.Material.Define(stage, f"{looks}/{link}")
            shader = UsdShade.Shader.Define(stage, f"{looks}/{link}/shader")
            shader.CreateIdAttr("UsdPreviewSurface")
            shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*NEUTRAL))
            shader.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(0.0, 0.0, 0.0))
            shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.5)
            mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
            self.materials[link], self.shaders[link] = mat, shader
        self.bound = False
        self._draw = None
        self.drawn = {"lines": 0, "points": 0}
        # what the panel shows
        self.peak_text, self.contact_text = "", ""
        self.contacts: list[tuple] = []  # (position, normal, force N) of the last frame

    # ------------------------------------------------------------------ inputs
    @staticmethod
    def _arm(msg: JointState):
        e = dict(zip(msg.name, msg.effort))
        return np.array([e[j] for j in ARM_JOINTS]) if all(j in e for j in ARM_JOINTS) else None

    def _on_ext(self, msg):
        v = self._arm(msg)
        if v is not None:
            self.ext, self.ext_time = v, time.monotonic()

    def _on_load(self, msg):
        v = self._arm(msg)
        if v is not None:
            self.load, self.load_time = v, time.monotonic()

    def _on_wrench(self, msg: WrenchStamped):
        f = msg.wrench.force
        self.wrench, self.wrench_time = np.array([f.x, f.y, f.z]), time.monotonic()

    @staticmethod
    def _fresh(t: float) -> bool:
        return time.monotonic() - t < 0.5

    # ------------------------------------------------------------------ per frame
    def update(self, q_real: np.ndarray | None, haptic: bool) -> None:
        if not self.enabled:
            self._unbind()
            self._clear_draw()
            self.peak_text = self.contact_text = ""
            return
        self._bind()
        values = self._link_values()
        for link in ARM_LINKS + HAND_LINKS:
            v = values.get(link)
            self._set_color(link, NEUTRAL if v is None else colormap(v))
        lines, points = [], []
        if self.kind == KINDS[0] and q_real is not None and self.wrench is not None and self._fresh(self.wrench_time):
            lines += self._gripper_arrow(q_real)
        if haptic and self.contacts_enabled:
            c_lines, c_points = self._contact_spots()
            lines += c_lines
            points += c_points
        else:
            self.contacts, self.contact_text = [], ""
        self._redraw(lines, points)

    def _link_values(self) -> dict:
        out = {}
        if self.kind == KINDS[0]:
            if self.ext is None or not self._fresh(self.ext_time):
                self.peak_text = "No external torques from the robot (franka_robot_state_broadcaster)"
                return out
            mag = np.maximum(np.abs(self.ext) - EXT_NOISE, 0.0)
            v = mag / (EXT_FULL - EXT_NOISE)
            for i, link in enumerate(ARM_LINKS):
                out[link] = v[i]
            f = 0.0 if self.wrench is None or not self._fresh(self.wrench_time) else float(np.linalg.norm(self.wrench))
            for link in HAND_LINKS:
                out[link] = max(0.0, f - FORCE_MIN) / (FORCE_FULL - FORCE_MIN)
            i = int(np.argmax(np.abs(self.ext)))
            self.peak_text = f"Peak J{i + 1} {abs(self.ext[i]):.1f} N*m  |  gripper {f:.1f} N"
        else:
            if self.load is None or not self._fresh(self.load_time):
                self.peak_text = "No measured torques from the robot (franka_robot_state_broadcaster)"
                return out
            v = np.abs(self.load) / JOINT_LIMIT
            for i, link in enumerate(ARM_LINKS):
                out[link] = v[i]
            for link in HAND_LINKS:
                out[link] = v[6]
            i = int(np.argmax(v))
            self.peak_text = f"Peak J{i + 1} {v[i] * 100:.0f} % ({abs(self.load[i]):.1f} of {JOINT_LIMIT[i]:.0f} N*m)"
        return out

    def _gripper_arrow(self, q_real: np.ndarray) -> list:
        f = self.wrench
        n = float(np.linalg.norm(f))
        if n < FORCE_MIN:
            return []
        R = self.world_T_base[:3, :3]
        start = (self.world_T_base @ self.model.tcp(q_real))[:3, 3]  # from the gripper, along the force on it
        d = R @ (f / n)
        tip = start + d * min(ARROW_MAX, n * ARROW_PER_N)
        color = (*colormap((n - FORCE_MIN) / (FORCE_FULL - FORCE_MIN)), 1.0)
        side = np.cross(d, [0.0, 0.0, 1.0] if abs(d[2]) < 0.9 else [1.0, 0.0, 0.0])
        side = side / np.linalg.norm(side) * 0.025
        head = tip - d * 0.04
        return [(start, tip, color, 10.0), (tip, head + side, color, 10.0), (tip, head - side, color, 10.0)]

    def _contact_spots(self):
        from omni.physx import get_physx_simulation_interface

        report = get_physx_simulation_interface().get_contact_report()
        headers, data = report[0], report[1]
        prefix = self.robot_path + "/"
        contacts = []
        for h in headers:
            a0 = str(PhysicsSchemaTools.intToSdfPath(h.actor0))
            a1 = str(PhysicsSchemaTools.intToSdfPath(h.actor1))
            if not (a0.startswith(prefix) or a1.startswith(prefix)):
                continue
            for k in range(h.contact_data_offset, h.contact_data_offset + h.num_contact_data):
                c = data[k]
                imp = np.array([c.impulse[0], c.impulse[1], c.impulse[2]])
                force = float(np.linalg.norm(imp)) / self.physics_dt
                contacts.append((np.array([c.position[0], c.position[1], c.position[2]]),
                                 np.array([c.normal[0], c.normal[1], c.normal[2]]), force))
        self.contacts = contacts
        if not contacts:
            self.contact_text = "Sim contacts: none"
            return [], []
        fmax = max(f for _, _, f in contacts)
        self.contact_text = f"Sim contacts: {len(contacts)}, max {fmax:.0f} N"
        lines, points = [], []
        for p, nrm, f in contacts:
            color = (*colormap(f / CONTACT_FULL), 1.0)
            v = min(1.0, f / CONTACT_FULL)
            points.append((p, color, 18.0 + 30.0 * v))
            lines.append((p, p + nrm * (0.02 + 0.06 * v), color, 6.0))
        return lines, points

    # ------------------------------------------------------------------ USD / drawing
    def _bind(self) -> None:
        if self.bound:
            return
        for link, mat in self.materials.items():
            prim = self.stage.GetPrimAtPath(f"{self.robot_path}/{link}")
            if prim:
                UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat, UsdShade.Tokens.strongerThanDescendants)
        self.bound = True

    def _unbind(self) -> None:
        if not self.bound:
            return
        for link in self.materials:
            prim = self.stage.GetPrimAtPath(f"{self.robot_path}/{link}")
            if prim:
                UsdShade.MaterialBindingAPI(prim).UnbindDirectBinding()
        self.bound = False

    def _set_color(self, link: str, color) -> None:
        old = self.colors.get(link)
        if old is not None and max(abs(a - b) for a, b in zip(old, color)) < 0.01:
            return
        self.colors[link] = color
        self.shaders[link].GetInput("diffuseColor").Set(Gf.Vec3f(*color))
        glow = 0.0 if color == NEUTRAL else 0.25
        self.shaders[link].GetInput("emissiveColor").Set(Gf.Vec3f(*color) * glow)

    def _drawer(self):
        if self._draw is None:
            from isaacsim.core.utils.extensions import enable_extension

            enable_extension("isaacsim.util.debug_draw")
            from isaacsim.util.debug_draw import _debug_draw

            self._draw = _debug_draw.acquire_debug_draw_interface()
        return self._draw

    def _clear_draw(self) -> None:
        if self.drawn["lines"] or self.drawn["points"]:
            d = self._drawer()
            d.clear_lines()
            d.clear_points()
            self.drawn = {"lines": 0, "points": 0}

    def _redraw(self, lines: list, points: list) -> None:
        if not lines and not points:
            self._clear_draw()
            return
        d = self._drawer()
        d.clear_lines()
        d.clear_points()
        if lines:
            d.draw_lines([tuple(map(float, l[0])) for l in lines], [tuple(map(float, l[1])) for l in lines],
                         [l[2] for l in lines], [l[3] for l in lines])
        if points:
            d.draw_points([tuple(map(float, p[0])) for p in points], [p[1] for p in points], [p[2] for p in points])
        self.drawn = {"lines": len(lines), "points": len(points)}

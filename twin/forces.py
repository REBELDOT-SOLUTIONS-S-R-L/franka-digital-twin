"""Forces overlay on the mirrored arm (the panel's "Forces" section).

Two views of the real robot, available in every mode:
  External force  each link i is coloured by joint i's estimated external torque (tau_ext_hat_filtered),
                  and an arrow at the gripper shows the external force there (O_F_ext_hat_K, base frame).
                  Franka measures torque per joint, not where on the arm a push lands: a push on link 5
                  shows on joints 1-5, so the colours tell how much each joint feels, not the exact spot.
  Joint load      each link i is coloured by |measured torque of joint i| / its torque limit.
Haptic mode adds the simulated contacts: the contact points where the simulated arm touches a scene
object are grouped by distance (points closer than CLUSTER_RADIUS join one group), and every group is
shown as a disk lying on the touched surface. One touch = one disk; two parts of the arm = two disks.
Size and colour follow the torque the real robot pushes back with (haptic controller status, full =
PUSH_FULL), not the simulated contact force: the sim arm's stiff drives saturate on the first touch
(~200 N), so that force only says touching or not. With several disks, each gets its share of the
push-back by its share of the simulated force. PhysX also reports look-ahead contacts up to a few mm
before a touch (positive separation, no force); those are dropped.

Real data comes from franka_robot_state_broadcaster (fr3_twin_bringup sets its convenience topics to
50 Hz). Links are tinted with one material per link bound with strongerThanDescendants on the link
prim; turning the overlay off removes those bindings and the arm's own materials show again. The arrow
and the disks are plain USD shapes (no physics) under /World/forces_viz, hidden when not in use.
"""

from __future__ import annotations

import time

import numpy as np
from geometry_msgs.msg import WrenchStamped
from pxr import Gf, PhysicsSchemaTools, Sdf, UsdGeom, UsdShade
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState

from fr3_twin_commander.kinematics import ARM_JOINTS

BROADCASTER = "/twin_relay/franka_robot_state_broadcaster"  # via twin_relay on the robot PC
JOINT_LIMIT = np.array([87.0, 87.0, 87.0, 87.0, 12.0, 12.0, 12.0])  # N*m, FR3 torque limits
EXT_FULL = np.array([20.0, 20.0, 20.0, 20.0, 8.0, 8.0, 5.0])        # N*m external torque shown fully red (= haptic max torque)
EXT_NOISE = 0.5        # N*m: smaller external torques are shown as none (estimate noise)
FORCE_FULL = 30.0      # N: gripper external force shown fully red; also the arrow scale reference
FORCE_MIN = 2.0        # N: no gripper arrow below this
ARROW_PER_N = 0.01     # m of arrow per N
ARROW_MIN, ARROW_MAX = 0.10, 0.30  # m
ARROW_SHAFT_R = 0.010  # m
ARROW_HEAD_R, ARROW_HEAD_LEN = 0.028, 0.06  # m
PUSH_FULL = 20.0       # N*m: robot push-back torque shown fully red / largest disk (= haptic MAX_TORQUE)
TOUCH_SEPARATION = 0.0003  # m: contact points farther apart than this are PhysX look-ahead, not a touch
TOUCH_FORCE = 1.0      # N: ... unless they carry force
DISK_MIN_R, DISK_MAX_R = 0.04, 0.12  # m: disk radius at no push-back / full push-back
CLUSTER_RADIUS = 2 * DISK_MIN_R  # m: contact points closer than this (their disks would overlap) are one zone
DISK_THICK = 0.0015    # m (centred on the surface, so it shows on both sides)
DISK_POOL = 8          # at most this many disks
CONTACT_HOLD = 0.15    # s: keep the disks this long after the contact report goes quiet (no flicker)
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


def cluster_contacts(contacts: list, radius: float = CLUSTER_RADIUS) -> list:
    """Group (position, normal, force[, separation]) contacts: points within `radius` of each other (chained)
    are one zone.

    Returns [(centre, normal, total force, spread, min separation)] sorted by force, largest first; centre
    and normal are force-weighted (normals sign-aligned first: only the surface's axis matters).
    """
    n = len(contacts)
    parent = list(range(n))

    def find(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    pos = np.array([c[0] for c in contacts]).reshape(-1, 3)
    for i in range(n):
        d = np.linalg.norm(pos[i + 1:] - pos[i], axis=1)
        for j in np.nonzero(d < radius)[0]:
            parent[find(i + 1 + int(j))] = find(i)
    groups: dict = {}
    for i in range(n):
        groups.setdefault(find(i), []).append(i)
    zones = []
    for idx in groups.values():
        f = np.array([max(contacts[i][2], 0.0) for i in idx])
        w = f + 1e-3  # zero-force points still count for the position
        centre = (pos[idx] * w[:, None]).sum(0) / w.sum()
        ref = np.asarray(contacts[idx[0]][1], dtype=float)
        nsum = np.zeros(3)
        for k, i in enumerate(idx):
            nv = np.asarray(contacts[i][1], dtype=float)
            nsum += w[k] * (nv if np.dot(nv, ref) >= 0 else -nv)
        nn = np.linalg.norm(nsum)
        normal = nsum / nn if nn > 1e-9 else np.array([0.0, 0.0, 1.0])
        spread = float(np.max(np.linalg.norm(pos[idx] - centre, axis=1)))
        sep = min((contacts[i][3] if len(contacts[i]) > 3 else 0.0) for i in idx)
        zones.append((centre, normal, float(f.sum()), spread, float(sep)))
    zones.sort(key=lambda z: -z[2])
    return zones


def _z_to(d: np.ndarray) -> Gf.Quatd:
    """Rotation taking +Z to the unit vector d."""
    if d[2] < -0.9999:
        return Gf.Quatd(0.0, 1.0, 0.0, 0.0)  # 180 deg about X
    return Gf.Rotation(Gf.Vec3d(0.0, 0.0, 1.0), Gf.Vec3d(*map(float, d))).GetQuat()


class ForceOverlay:
    def __init__(self, stage, node, robot_path: str, world_T_base: np.ndarray, model, looks: str = "/World/Looks/forces",
                 viz: str = "/World/forces_viz"):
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
        self._build_shapes(viz, looks)
        self.shown = {"arrow": False, "disks": 0}
        # what the panel shows
        self.peak_text, self.contact_text = "", ""
        self.contacts: list[tuple] = []  # (position, normal, force N) of the last report
        self.zones: list[tuple] = []     # (centre, normal, force N, spread m, min separation m) shown as disks
        self.push = 0.0                  # N*m, the robot's push-back torque (haptic status), set by the caller
        self.levels: list[float] = []    # 0..1 per shown disk
        self._contact_time = 0.0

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
    def load_fraction(self) -> np.ndarray | None:
        """|measured torque| / limit per joint (0..1+), or None without fresh data."""
        if self.load is None or not self._fresh(self.load_time):
            return None
        return np.abs(self.load) / JOINT_LIMIT

    def push_level(self) -> float:
        """0..1: the robot's push-back torque on the colour scale (the panel's contact slider)."""
        return float(np.clip(self.push / PUSH_FULL, 0.0, 1.0))

    def update(self, q_real: np.ndarray | None, haptic: bool) -> None:
        if not self.enabled:
            self._unbind()
            self._show_arrow(None)
            self._show_disks([])
            self.peak_text = self.contact_text = ""
            return
        self._bind()
        values = self._link_values()
        for link in ARM_LINKS + HAND_LINKS:
            v = values.get(link)
            self._set_color(link, NEUTRAL if v is None else colormap(v))
        arrow = None
        if self.kind == KINDS[0] and q_real is not None and self.wrench is not None and self._fresh(self.wrench_time):
            arrow = self._gripper_arrow(q_real)
        self._show_arrow(arrow)
        if haptic and self.contacts_enabled:
            self._show_disks(self._contact_zones())
        else:
            self.contacts, self.zones, self.levels, self.contact_text = [], [], [], ""
            self._show_disks([])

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

    def _gripper_arrow(self, q_real: np.ndarray):
        """(start, unit direction, length, colour) of the gripper force arrow, or None."""
        f = self.wrench
        n = float(np.linalg.norm(f))
        if n < FORCE_MIN:
            return None
        start = (self.world_T_base @ self.model.tcp(q_real))[:3, 3]  # from the gripper, along the force on it
        d = self.world_T_base[:3, :3] @ (f / n)
        length = float(np.clip(n * ARROW_PER_N, ARROW_MIN, ARROW_MAX))
        return start, d, length, colormap((n - FORCE_MIN) / (FORCE_FULL - FORCE_MIN))

    def _contact_zones(self) -> list:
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
                                 np.array([c.normal[0], c.normal[1], c.normal[2]]), force, float(c.separation)))
        # a zone is a touch only if one of its points touches or carries force (not look-ahead)
        zones = [z for z in cluster_contacts(contacts) if z[4] <= TOUCH_SEPARATION or z[2] >= TOUCH_FORCE]
        now = time.monotonic()
        if zones:
            self.contacts, self.zones, self._contact_time = contacts, zones, now
        elif now - self._contact_time > CONTACT_HOLD:
            self.contacts, self.zones = [], []
        fmax = max([z[2] for z in self.zones] or [0.0])
        level = self.push_level()
        self.levels = [level * (z[2] / fmax if fmax > 1e-6 else 1.0) for z in self.zones]
        self.contact_text = (f"Sim contacts: {len(self.zones)}  |  push-back {self.push:.1f} N*m" if self.zones
                             else "Sim contacts: none")
        return self.zones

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

    def _material(self, path: str):
        mat = UsdShade.Material.Define(self.stage, path)
        shader = UsdShade.Shader.Define(self.stage, f"{path}/shader")
        shader.CreateIdAttr("UsdPreviewSurface")
        shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*NEUTRAL))
        shader.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(0.0, 0.0, 0.0))
        shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.4)
        mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
        return mat, shader

    @staticmethod
    def _xform_ops(prim, scale: bool = False):
        x = UsdGeom.Xformable(prim)
        x.ClearXformOpOrder()
        ops = [x.AddTranslateOp(), x.AddOrientOp(UsdGeom.XformOp.PrecisionDouble)]
        if scale:
            ops.append(x.AddScaleOp())
        return ops

    def _build_shapes(self, viz: str, looks: str) -> None:
        """The gripper arrow (shaft + cone along +Z) and a pool of contact disks (unit cylinders, scaled)."""
        st = self.stage
        UsdGeom.Xform.Define(st, viz)
        arrow = UsdGeom.Xform.Define(st, f"{viz}/arrow")
        self.arrow_ops = self._xform_ops(arrow)
        self.arrow_shaft = UsdGeom.Cylinder.Define(st, f"{viz}/arrow/shaft")
        self.arrow_shaft.CreateAxisAttr("Z")
        self.arrow_shaft.CreateRadiusAttr(ARROW_SHAFT_R)
        self.arrow_shaft_ops = UsdGeom.Xformable(self.arrow_shaft).AddTranslateOp()
        self.arrow_head = UsdGeom.Cone.Define(st, f"{viz}/arrow/head")
        self.arrow_head.CreateAxisAttr("Z")
        self.arrow_head.CreateRadiusAttr(ARROW_HEAD_R)
        self.arrow_head.CreateHeightAttr(ARROW_HEAD_LEN)
        self.arrow_head_ops = UsdGeom.Xformable(self.arrow_head).AddTranslateOp()
        mat, self.arrow_shader = self._material(f"{looks}/arrow")
        UsdShade.MaterialBindingAPI.Apply(arrow.GetPrim()).Bind(mat, UsdShade.Tokens.strongerThanDescendants)
        self.arrow = arrow
        arrow.MakeInvisible()
        self.disks = []
        for k in range(DISK_POOL):
            xf = UsdGeom.Xform.Define(st, f"{viz}/disk{k}")
            ops = self._xform_ops(xf, scale=True)
            self._disk_mesh(f"{viz}/disk{k}/shape")
            mat, shader = self._material(f"{looks}/disk{k}")
            UsdShade.MaterialBindingAPI.Apply(xf.GetPrim()).Bind(mat, UsdShade.Tokens.strongerThanDescendants)
            xf.MakeInvisible()
            self.disks.append({"xf": xf, "ops": ops, "shader": shader, "visible": False, "color": None})
        self._arrow_visible, self._arrow_color = False, None

    def _disk_mesh(self, path: str, sides: int = 64) -> None:
        """Unit disk (radius 1, height 1, centred, axis Z) as a smooth-edged prism mesh."""
        a = np.linspace(0.0, 2.0 * np.pi, sides, endpoint=False)
        ring = [(float(np.cos(t)), float(np.sin(t))) for t in a]
        pts = [Gf.Vec3f(x, y, 0.5) for x, y in ring] + [Gf.Vec3f(x, y, -0.5) for x, y in ring]
        pts += [Gf.Vec3f(0, 0, 0.5), Gf.Vec3f(0, 0, -0.5)]
        top, bot = 2 * sides, 2 * sides + 1
        counts, idx = [], []
        for i in range(sides):
            j = (i + 1) % sides
            counts += [3, 3, 4]
            idx += [top, i, j, bot, sides + j, sides + i, i, sides + i, sides + j, j]
        mesh = UsdGeom.Mesh.Define(self.stage, path)
        mesh.CreatePointsAttr(pts)
        mesh.CreateFaceVertexCountsAttr(counts)
        mesh.CreateFaceVertexIndicesAttr(idx)
        mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
        mesh.CreateDoubleSidedAttr(True)
        mesh.CreateExtentAttr([Gf.Vec3f(-1, -1, -0.5), Gf.Vec3f(1, 1, 0.5)])

    @staticmethod
    def _paint(shader, color, glow: float) -> None:
        shader.GetInput("diffuseColor").Set(Gf.Vec3f(*color))
        shader.GetInput("emissiveColor").Set(Gf.Vec3f(*color) * glow)

    def _show_arrow(self, arrow) -> None:
        if arrow is None:
            if self._arrow_visible:
                self.arrow.MakeInvisible()
                self._arrow_visible = False
            self.shown["arrow"] = False
            return
        start, d, length, color = arrow
        shaft = max(length - ARROW_HEAD_LEN, 0.01)
        self.arrow_ops[0].Set(Gf.Vec3d(*map(float, start)))
        self.arrow_ops[1].Set(_z_to(d))
        self.arrow_shaft.GetHeightAttr().Set(shaft)
        self.arrow_shaft_ops.Set(Gf.Vec3d(0.0, 0.0, shaft / 2.0))
        self.arrow_head_ops.Set(Gf.Vec3d(0.0, 0.0, shaft + ARROW_HEAD_LEN / 2.0))
        if self._arrow_color is None or max(abs(a - b) for a, b in zip(self._arrow_color, color)) > 0.01:
            self._paint(self.arrow_shader, color, 0.5)
            self._arrow_color = color
        if not self._arrow_visible:
            self.arrow.MakeVisible()
            self._arrow_visible = True
        self.shown["arrow"] = True

    def _show_disks(self, zones: list) -> None:
        for k, disk in enumerate(self.disks):
            if k >= len(zones):
                if disk["visible"]:
                    disk["xf"].MakeInvisible()
                    disk["visible"] = False
                continue
            centre, normal = zones[k][0], zones[k][1]
            v = self.levels[k] if k < len(self.levels) else 0.0
            r = DISK_MIN_R + (DISK_MAX_R - DISK_MIN_R) * v
            disk["ops"][0].Set(Gf.Vec3d(*map(float, centre)))
            disk["ops"][1].Set(_z_to(normal))
            disk["ops"][2].Set(Gf.Vec3f(r, r, DISK_THICK))
            color = colormap(v)
            if disk["color"] is None or max(abs(a - b) for a, b in zip(disk["color"], color)) > 0.01:
                self._paint(disk["shader"], color, 0.6)
                disk["color"] = color
            if not disk["visible"]:
                disk["xf"].MakeVisible()
                disk["visible"] = True
        self.shown["disks"] = min(len(zones), len(self.disks))

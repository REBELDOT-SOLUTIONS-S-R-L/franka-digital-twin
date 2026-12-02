"""FR3 kinematics from the robot's URDF: forward kinematics, TCP Jacobian, damped least-squares IK,
and per-link collision point clouds. Pure numpy, no ROS: shared by the Isaac Sim twin (target IK)
and the robot-side commander (motion checks), so both use exactly the same model.
"""

from __future__ import annotations

import os
import struct
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field

import numpy as np

ARM_JOINTS = [f"fr3_joint{i}" for i in range(1, 8)]
FINGER_JOINT = "fr3_finger_joint1"
TCP_LINK = "fr3_hand_tcp"


def _rpy_matrix(r: float, p: float, y: float) -> np.ndarray:
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
    )


def _transform(xyz, rpy) -> np.ndarray:
    t = np.eye(4)
    t[:3, :3] = _rpy_matrix(*rpy)
    t[:3, 3] = xyz
    return t


def _axis_angle(axis: np.ndarray, angle: float) -> np.ndarray:
    axis = axis / np.linalg.norm(axis)
    k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + np.sin(angle) * k + (1 - np.cos(angle)) * k @ k


def rotation_error(r_target: np.ndarray, r_current: np.ndarray) -> np.ndarray:
    """Axis-angle vector rotating r_current onto r_target (world frame)."""
    r = r_target @ r_current.T
    angle = np.arccos(np.clip((np.trace(r) - 1) / 2, -1.0, 1.0))
    if angle < 1e-9:
        return np.zeros(3)
    v = np.array([r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]])
    if np.pi - angle < 1e-6:  # 180 deg: use the symmetric part
        w, vecs = np.linalg.eigh((r + r.T) / 2)
        return vecs[:, np.argmax(w)] * angle
    return v / (2 * np.sin(angle)) * angle


@dataclass
class Joint:
    name: str
    type: str
    parent: str
    child: str
    origin: np.ndarray
    axis: np.ndarray
    lower: float = -np.inf
    upper: float = np.inf
    velocity: float = np.inf
    mimic: str | None = None
    multiplier: float = 1.0
    offset: float = 0.0


@dataclass
class FR3Model:
    root: str
    joints: dict[str, Joint]
    order: list[Joint]                      # parent-before-child traversal
    collision_points: dict[str, np.ndarray] = field(default_factory=dict)  # link -> (N, 3) in link frame

    # ------------------------------------------------------------------ loading
    @classmethod
    def from_urdf(cls, urdf_path: str, load_collision: bool = True) -> "FR3Model":
        tree = ET.parse(urdf_path).getroot()
        joints: dict[str, Joint] = {}
        for j in tree.findall("joint"):
            origin = j.find("origin")
            xyz = [float(v) for v in (origin.get("xyz", "0 0 0") if origin is not None else "0 0 0").split()]
            rpy = [float(v) for v in (origin.get("rpy", "0 0 0") if origin is not None else "0 0 0").split()]
            axis_el = j.find("axis")
            axis = np.array([float(v) for v in (axis_el.get("xyz") if axis_el is not None else "1 0 0").split()])
            joint = Joint(j.get("name"), j.get("type"), j.find("parent").get("link"), j.find("child").get("link"),
                          _transform(xyz, rpy), axis)
            limit = j.find("limit")
            if limit is not None and joint.type in ("revolute", "prismatic"):
                joint.lower, joint.upper = float(limit.get("lower")), float(limit.get("upper"))
                joint.velocity = float(limit.get("velocity", "inf"))
            mimic = j.find("mimic")
            if mimic is not None:
                joint.mimic = mimic.get("joint")
                joint.multiplier = float(mimic.get("multiplier", "1"))
                joint.offset = float(mimic.get("offset", "0"))
            joints[joint.name] = joint
        children = {j.child for j in joints.values()}
        links = [l.get("name") for l in tree.findall("link")]
        root = next(l for l in links if l not in children)
        order, frontier = [], [root]
        while frontier:
            link = frontier.pop(0)
            for j in joints.values():
                if j.parent == link:
                    order.append(j)
                    frontier.append(j.child)
        model = cls(root, joints, order)
        if load_collision:
            model.collision_points = _collision_points(tree, os.path.dirname(os.path.abspath(urdf_path)))
            model.capsules = _capsules(tree, joints)
        return model

    capsules: dict[str, list] = field(default_factory=dict)  # owning link -> [(sc_link, p0, p1, radius)]

    def self_collisions(self, q: np.ndarray, pairs: list[tuple[str, str]], finger: float = 0.04,
                        margin: float = 0.0) -> list[tuple[str, str, float]]:
        """Link pairs whose self-collision capsules come closer than `margin` (negative = overlap).

        Uses Franka's own coarse self-collision model (the *_sc capsules of franka_description,
        with_sc:=true). Returns [(link_a, link_b, distance)] for the offending pairs.
        """
        poses = self.fk(q, finger)
        world = {}
        for link, caps in self.capsules.items():
            world[link] = [(poses[sc][:3, :3] @ p0 + poses[sc][:3, 3], poses[sc][:3, :3] @ p1 + poses[sc][:3, 3], r)
                           for sc, p0, p1, r in caps]
        hits = []
        for a, b in pairs:
            d = min(_segment_distance(p0, p1, s0, s1) - ra - rb
                    for p0, p1, ra in world.get(a, []) for s0, s1, rb in world.get(b, []))
            if d < margin:
                hits.append((a, b, d))
        return hits

    # ------------------------------------------------------------------ limits
    def arm_limits(self) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        js = [self.joints[n] for n in ARM_JOINTS]
        return (np.array([j.lower for j in js]), np.array([j.upper for j in js]), np.array([j.velocity for j in js]))

    # ------------------------------------------------------------------ kinematics
    def fk(self, q: np.ndarray, finger: float = 0.04) -> dict[str, np.ndarray]:
        """All link poses (4x4) in the URDF root frame (`base`) for arm joints q[7] and finger position."""
        values = dict(zip(ARM_JOINTS, q))
        values[FINGER_JOINT] = finger
        poses = {self.root: np.eye(4)}
        for j in self.order:
            t = poses[j.parent] @ j.origin
            if j.type in ("revolute", "continuous", "prismatic"):
                v = values.get(j.name, 0.0)
                if j.mimic:
                    v = values.get(j.mimic, 0.0) * j.multiplier + j.offset
                m = np.eye(4)
                if j.type == "prismatic":
                    m[:3, 3] = j.axis * v
                else:
                    m[:3, :3] = _axis_angle(j.axis, v)
                t = t @ m
            poses[j.child] = t
        return poses

    def tcp(self, q: np.ndarray) -> np.ndarray:
        return self.fk(q)[TCP_LINK]

    def jacobian(self, q: np.ndarray, link: str = TCP_LINK) -> np.ndarray:
        """6x7 geometric Jacobian (linear; angular) of `link` in the base frame."""
        values = dict(zip(ARM_JOINTS, q))
        poses = {self.root: np.eye(4)}
        axes = {}
        for j in self.order:
            t = poses[j.parent] @ j.origin
            if j.name in values:
                axes[j.name] = (t[:3, :3] @ j.axis, t[:3, 3].copy())
                m = np.eye(4)
                m[:3, :3] = _axis_angle(j.axis, values[j.name])
                t = t @ m
            poses[j.child] = t
        p_end = poses[link][:3, 3]
        jac = np.zeros((6, 7))
        for i, name in enumerate(ARM_JOINTS):
            a, p = axes[name]
            jac[:3, i] = np.cross(a, p_end - p)
            jac[3:, i] = a
        return jac

    def ik(self, target: np.ndarray, q_seed: np.ndarray, iterations: int = 60, margin: float = 0.02,
           rot_weight: float = 0.5, damping: float = 0.05) -> tuple[np.ndarray, float, float]:
        """Damped least-squares IK for the TCP. Returns (q, position error m, rotation error rad).

        Starts from q_seed and stays within joint limits shrunk by `margin`; the result is the
        closest reachable configuration if the target is out of reach.
        """
        lo, hi, _ = self.arm_limits()
        lo, hi = lo + margin, hi - margin
        q = np.clip(np.asarray(q_seed, float).copy(), lo, hi)
        for _ in range(iterations):
            t = self.tcp(q)
            e_p = target[:3, 3] - t[:3, 3]
            e_r = rotation_error(target[:3, :3], t[:3, :3])
            if np.linalg.norm(e_p) < 1e-4 and np.linalg.norm(e_r) < 1e-3:
                break
            e = np.concatenate([e_p, rot_weight * e_r])
            jac = self.jacobian(q)
            jac[3:] *= rot_weight
            dq = jac.T @ np.linalg.solve(jac @ jac.T + damping**2 * np.eye(6), e)
            step = np.linalg.norm(dq)
            if step > 0.2:
                dq *= 0.2 / step
            q = np.clip(q + dq, lo, hi)
        t = self.tcp(q)
        return q, float(np.linalg.norm(target[:3, 3] - t[:3, 3])), float(np.linalg.norm(rotation_error(target[:3, :3], t[:3, :3])))

    def world_points(self, q: np.ndarray, finger: float = 0.04) -> dict[str, np.ndarray]:
        """Collision points of every link, in the base frame."""
        poses = self.fk(q, finger)
        return {link: pts @ poses[link][:3, :3].T + poses[link][:3, 3] for link, pts in self.collision_points.items()}


def self_collision_pairs(srdf_path: str, links: list[str]) -> list[tuple[str, str]]:
    """All pairs of `links` except those the SRDF disables (adjacent or never in contact)."""
    root = ET.parse(srdf_path).getroot()
    disabled = {frozenset((d.get("link1"), d.get("link2"))) for d in root.findall("disable_collisions")}
    return [(a, b) for i, a in enumerate(links) for b in links[i + 1:] if frozenset((a, b)) not in disabled]


# ---------------------------------------------------------------------- collision geometry
def _read_stl(path: str) -> np.ndarray:
    with open(path, "rb") as f:
        data = f.read()
    if data[:5].lower() == b"solid" and b"facet" in data[:400]:
        verts = [list(map(float, line.split()[1:4])) for line in data.decode(errors="ignore").splitlines()
                 if line.strip().startswith("vertex")]
        return np.array(verts)
    (n,) = struct.unpack("<I", data[80:84])
    rec = np.frombuffer(data[84:84 + 50 * n], dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]))
    return rec["v"].reshape(-1, 3).astype(float)


def _box_points(size, spacing: float = 0.008) -> np.ndarray:
    """Points on the surface of a box (centred at the origin)."""
    axes = [np.linspace(-s / 2, s / 2, max(2, int(np.ceil(s / spacing)) + 1)) for s in size]
    g = np.stack(np.meshgrid(*axes, indexing="ij"), -1).reshape(-1, 3)
    half = np.array(size) / 2
    return g[np.any(np.isclose(np.abs(g), half), axis=1)]


def _segment_distance(p0, p1, q0, q1) -> float:
    """Shortest distance between segments p0-p1 and q0-q1."""
    d1, d2, r = p1 - p0, q1 - q0, p0 - q0
    a, e, f = d1 @ d1, d2 @ d2, d2 @ r
    if a < 1e-12 and e < 1e-12:
        return float(np.linalg.norm(r))
    if a < 1e-12:
        s, t = 0.0, np.clip(f / e, 0, 1)
    else:
        c = d1 @ r
        if e < 1e-12:
            s, t = np.clip(-c / a, 0, 1), 0.0
        else:
            b = d1 @ d2
            den = a * e - b * b
            s = np.clip((b * f - c * e) / den, 0, 1) if den > 1e-12 else 0.0
            t = (b * s + f) / e
            if t < 0:
                s, t = np.clip(-c / a, 0, 1), 0.0
            elif t > 1:
                s, t = np.clip((b - c) / a, 0, 1), 1.0
    return float(np.linalg.norm((p0 + d1 * s) - (q0 + d2 * t)))


def _capsules(urdf: ET.Element, joints: dict[str, Joint]) -> dict[str, list]:
    """Franka's *_sc self-collision links: each cylinder + its two end spheres is one capsule."""
    parent_of = {j.child: j.parent for j in joints.values()}
    out: dict[str, list] = {}
    for link in urdf.findall("link"):
        name = link.get("name")
        if not name.endswith("_sc"):
            continue
        shapes = []
        for col in link.findall("collision"):
            geom = col.find("geometry")[0]
            origin = col.find("origin")
            xyz = np.array([float(v) for v in (origin.get("xyz", "0 0 0") if origin is not None else "0 0 0").split()])
            shapes.append((geom.tag, float(geom.get("radius", 0)), xyz))
        caps = []
        for i, (tag, radius, _) in enumerate(shapes):
            if tag == "cylinder" and i + 2 < len(shapes) and shapes[i + 1][0] == shapes[i + 2][0] == "sphere":
                caps.append((name, shapes[i + 1][2], shapes[i + 2][2], radius))
        out.setdefault(parent_of[name], []).extend(caps)
    return out


def _collision_points(urdf: ET.Element, base_dir: str) -> dict[str, np.ndarray]:
    out = {}
    for link in urdf.findall("link"):
        if link.get("name").endswith("_sc"):
            continue
        pts = []
        for col in link.findall("collision"):
            origin = col.find("origin")
            xyz = [float(v) for v in (origin.get("xyz", "0 0 0") if origin is not None else "0 0 0").split()]
            rpy = [float(v) for v in (origin.get("rpy", "0 0 0") if origin is not None else "0 0 0").split()]
            t = _transform(xyz, rpy)
            geom = col.find("geometry")
            mesh, box = geom.find("mesh"), geom.find("box")
            if mesh is not None:
                path = os.path.join(base_dir, mesh.get("filename").replace("package://", ""))
                if not os.path.exists(path):
                    continue
                p = np.unique(np.round(_read_stl(path), 5), axis=0)
            elif box is not None:
                p = _box_points([float(v) for v in box.get("size").split()])
            else:
                continue
            pts.append(p @ t[:3, :3].T + t[:3, 3])
        if pts:
            out[link.get("name")] = np.concatenate(pts)
    return out

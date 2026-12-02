"""Point-to-point joint-space plans for the FR3, with the checks the commander applies before motion.

A plan is a straight line in joint space from the measured start to the goal, timed with a
quintic (zero velocity and acceleration at both ends). Its duration is the shortest one that
keeps every joint under its speed and acceleration caps and the TCP under its speed cap.
The whole path is then sampled and checked against joint limits, the table, a workspace box
and Franka's self-collision capsules. Pure numpy: used by the commander (authoritative) and
by the twin (preview).
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from .kinematics import TCP_LINK, FR3Model

# Quintic s(t) = 10t^3 - 15t^4 + 6t^5: peak ds/dt = 15/8, peak |d2s/dt2| = 10/sqrt(3).
_PEAK_VEL = 15.0 / 8.0
_PEAK_ACC = 10.0 / np.sqrt(3.0)


@dataclass
class Limits:
    max_joint_speed: float = 0.5        # rad/s, every arm joint (also capped by the URDF limits)
    max_joint_acc: float = 1.0          # rad/s^2
    max_tcp_speed: float = 0.10         # m/s
    joint_limit_margin: float = 0.05    # rad inside the URDF limits
    min_duration: float = 1.0           # s
    max_duration: float = 30.0          # s
    table_z: float = 0.0                # table top in the base frame (robot stands on it)
    table_clearance: float = 0.01       # every collision point of the moving links stays this far above it
    workspace_min: tuple = (-0.80, -0.80, 0.0)   # TCP box in the base frame
    workspace_max: tuple = (0.85, 0.80, 1.20)
    self_collision_margin: float = 0.0  # m between Franka's (already inflated) capsules
    sample_period: float = 0.02         # s between checked samples
    point_period: float = 0.05          # s between trajectory points sent to the controller


@dataclass
class Plan:
    ok: bool
    reason: str
    q_start: np.ndarray
    q_goal: np.ndarray
    duration: float = 0.0
    times: np.ndarray = field(default_factory=lambda: np.zeros(0))
    positions: np.ndarray = field(default_factory=lambda: np.zeros((0, 7)))
    velocities: np.ndarray = field(default_factory=lambda: np.zeros((0, 7)))
    accelerations: np.ndarray = field(default_factory=lambda: np.zeros((0, 7)))
    tcp_path: np.ndarray = field(default_factory=lambda: np.zeros((0, 3)))
    max_tcp_speed: float = 0.0
    finger_goal: float | None = None

    def summary(self) -> dict:
        return {
            "ok": self.ok, "reason": self.reason, "duration": round(self.duration, 3),
            "max_joint_delta": round(float(np.max(np.abs(self.q_goal - self.q_start))), 4),
            "max_tcp_speed": round(self.max_tcp_speed, 4), "points": int(len(self.times)),
            "finger_goal": self.finger_goal,
        }


# Links that move with the arm (link0 and link1 only rotate about the vertical, on the table).
MOVING_LINKS = ["fr3_link2", "fr3_link3", "fr3_link4", "fr3_link5", "fr3_link6", "fr3_link7", "fr3_hand",
                "fr3_leftfinger", "fr3_rightfinger"]


def _profile(q0, q1, duration, t):
    tau = np.clip(t / duration, 0.0, 1.0)[:, None]
    d = (q1 - q0)[None, :]
    s = 10 * tau**3 - 15 * tau**4 + 6 * tau**5
    ds = (30 * tau**2 - 60 * tau**3 + 30 * tau**4) / duration
    dds = (60 * tau - 180 * tau**2 + 120 * tau**3) / duration**2
    return q0 + d * s, d * ds, d * dds


def plan_motion(model: FR3Model, q_start, q_goal, limits: Limits, pairs: list[tuple[str, str]],
                finger: float = 0.04, finger_goal: float | None = None) -> Plan:
    q0, q1 = np.asarray(q_start, float), np.asarray(q_goal, float)
    plan = Plan(False, "", q0, q1, finger_goal=finger_goal)
    lo, hi, vel = model.arm_limits()
    lo_m, hi_m = lo + limits.joint_limit_margin, hi - limits.joint_limit_margin
    if q0.shape != (7,) or q1.shape != (7,) or not (np.all(np.isfinite(q0)) and np.all(np.isfinite(q1))):
        plan.reason = "start/goal must be 7 finite joint values"
        return plan
    out = np.where((q1 < lo_m) | (q1 > hi_m))[0]
    if len(out):
        plan.reason = "goal outside joint limits (with margin): " + ", ".join(f"fr3_joint{i + 1}" for i in out)
        return plan
    if finger_goal is not None and not (0.0 <= finger_goal <= 0.04):
        plan.reason = "gripper goal must be 0..0.04 m per finger"
        return plan

    delta = np.abs(q1 - q0)
    v_cap = np.minimum(vel, limits.max_joint_speed)
    duration = max(limits.min_duration,
                   float(np.max(_PEAK_VEL * delta / v_cap)),
                   float(np.max(np.sqrt(_PEAK_ACC * delta / limits.max_joint_acc))))
    # Stretch until the TCP speed cap holds (it scales exactly with 1/duration).
    t = np.arange(0.0, duration + 1e-9, limits.sample_period)
    pos, _, _ = _profile(q0, q1, duration, t)
    tcp = np.array([model.tcp(q)[:3, 3] for q in pos])
    speed = np.max(np.linalg.norm(np.diff(tcp, axis=0), axis=1) / limits.sample_period) if len(t) > 1 else 0.0
    if speed > limits.max_tcp_speed:
        duration *= speed / limits.max_tcp_speed * 1.02
    if duration > limits.max_duration:
        plan.reason = f"motion would take {duration:.1f} s (> {limits.max_duration:.0f} s): choose a closer goal"
        return plan

    # Check the whole path at sample_period.
    t = np.append(np.arange(0.0, duration, limits.sample_period), duration)
    pos, _, _ = _profile(q0, q1, duration, t)
    tcp = np.zeros((len(t), 3))
    for k, q in enumerate(pos):
        f = finger if finger_goal is None or k < len(t) - 1 else min(finger, finger_goal)
        tcp[k] = model.fk(q, f)[TCP_LINK][:3, 3]
        problem = check_configuration(model, q, f, limits, pairs)
        if problem:
            plan.reason = f"{problem} at t = {t[k]:.2f} s"
            return plan
    plan.tcp_path = tcp
    plan.max_tcp_speed = float(np.max(np.linalg.norm(np.diff(tcp, axis=0), axis=1) / np.diff(t))) if len(t) > 1 else 0.0

    # Trajectory points for the controller: every point_period, ending exactly at the goal at rest.
    times = np.append(np.arange(limits.point_period, duration, limits.point_period), duration)
    plan.positions, plan.velocities, plan.accelerations = _profile(q0, q1, duration, times)
    plan.times, plan.duration, plan.ok, plan.reason = times, duration, True, "ok"
    return plan


def check_configuration(model: FR3Model, q, finger: float, limits: Limits, pairs: list[tuple[str, str]]) -> str:
    """Why configuration q is unsafe (table, workspace box, self-collision), or "" if it is fine."""
    pts = model.world_points(q, finger)
    for link in MOVING_LINKS:
        z = float(pts[link][:, 2].min())
        if z < limits.table_z + limits.table_clearance:
            return f"{link} would come within {limits.table_clearance * 100:.0f} cm of the table (z = {z:.3f} m)"
    tcp = model.fk(q, finger)[TCP_LINK][:3, 3]
    if np.any(tcp < np.array(limits.workspace_min)) or np.any(tcp > np.array(limits.workspace_max)):
        return f"TCP leaves the workspace box ({np.round(tcp, 3).tolist()})"
    hits = model.self_collisions(q, pairs, finger, limits.self_collision_margin)
    if hits:
        a, b, d = hits[0]
        return f"self-collision {a} / {b} ({d * 100:.1f} cm)"
    return ""


def plan_at(plan: Plan, t: float) -> np.ndarray:
    """Planned arm position at time t (s since the start)."""
    return _profile(plan.q_start, plan.q_goal, plan.duration, np.array([t]))[0][0]

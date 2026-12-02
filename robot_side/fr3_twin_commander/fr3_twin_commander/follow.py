"""Live follow: smooth, limited motion toward a target that keeps moving.

Each time the twin's target changes, the commander predicts the whole motion from the
current commanded state (position AND velocity, so a new target never makes a jump) to the
new target at rest, checks every pose of it, and streams it to the joint trajectory
controller. Because every streamed trajectory ends at rest at a checked target, losing the
commander mid-motion leaves the robot finishing a checked move and stopping.

The generator is per joint, acceleration limited, with braking distance sqrt(2 a d), scaled so
no joint exceeds its speed cap and the TCP stays under max_tcp_speed. Pure numpy.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .kinematics import FR3Model
from .planner import Limits, check_configuration


@dataclass
class Motion:
    """A predicted motion: positions/velocities every dt, starting at t0 (monotonic seconds)."""
    t0: float
    dt: float
    q: np.ndarray   # (N, 7), q[0] = start
    v: np.ndarray   # (N, 7), v[-1] = 0

    @property
    def duration(self) -> float:
        return (len(self.q) - 1) * self.dt

    @property
    def goal(self) -> np.ndarray:
        return self.q[-1]

    def at(self, t: float) -> tuple[np.ndarray, np.ndarray]:
        """Commanded (position, velocity) at monotonic time t (held at the ends)."""
        s = (t - self.t0) / self.dt
        if s <= 0:
            return self.q[0].copy(), self.v[0].copy()
        k = int(s)
        if k >= len(self.q) - 1:
            return self.q[-1].copy(), np.zeros(7)
        a = s - k
        return (1 - a) * self.q[k] + a * self.q[k + 1], (1 - a) * self.v[k] + a * self.v[k + 1]


def rest(q: np.ndarray, t0: float, dt: float = 0.02) -> Motion:
    return Motion(t0, dt, np.array([q, q], float), np.zeros((2, 7)))


def predict(model: FR3Model, q0, v0, goal, limits: Limits, t0: float, dt: float = 0.02,
            max_duration: float = 15.0) -> Motion:
    """Motion from (q0, v0) to goal at rest, within the joint speed/acceleration and TCP speed caps."""
    _, _, urdf_vel = model.arm_limits()
    v_cap = np.minimum(urdf_vel, limits.max_joint_speed)
    acc = limits.max_joint_acc
    brake = 0.8 * acc  # brake a little below the cap so the discrete steps never overshoot
    q, v, goal = np.array(q0, float), np.array(v0, float), np.asarray(goal, float)
    qs, vs = [q.copy()], [v.copy()]
    lin = model.jacobian(q)[:3]
    for k in range(int(max_duration / dt)):
        e = goal - q
        if np.max(np.abs(e)) < 1e-5 and np.max(np.abs(v)) < 1e-4:
            break
        v_des = np.sign(e) * np.minimum(np.sqrt(2 * brake * np.abs(e)), np.abs(e) / dt)
        scale = np.max(np.abs(v_des) / v_cap)  # one factor for all joints keeps the direction
        if scale > 1:
            v_des /= scale
        if k % 5 == 0:  # the Jacobian changes slowly; refresh it every 0.1 s
            lin = model.jacobian(q)[:3]
        tcp, tcp_cap = np.linalg.norm(lin @ v_des), 0.9 * limits.max_tcp_speed  # margin for the stale Jacobian
        if tcp > tcp_cap:
            v_des *= tcp_cap / tcp
        v = v + np.clip(v_des - v, -acc * dt, acc * dt)
        q = q + v * dt
        qs.append(q.copy())
        vs.append(v.copy())
    qs[-1], vs[-1] = goal.copy(), np.zeros(7)  # land exactly, at rest (the controller requires it)
    return Motion(t0, dt, np.array(qs), np.array(vs))


def braking(q0, v0, t0: float, decel: float, dt: float = 0.02) -> Motion:
    """Stop as soon as possible: every joint slows down linearly, all reaching rest together."""
    q0, v0 = np.asarray(q0, float), np.asarray(v0, float)
    T = float(np.max(np.abs(v0))) / decel
    if T < dt:
        return rest(q0, t0, dt)
    n = int(np.ceil(T / dt))
    t = np.linspace(0.0, T, n + 1)[:, None]
    return Motion(t0, T / n, q0 + v0 * (t - t**2 / (2 * T)), v0 * (1 - t / T))


def check_motion(model: FR3Model, motion: Motion, finger: float, limits: Limits, pairs, step: float = 0.04) -> str:
    """Check the poses of a motion, one every `step` rad of joint travel (and the last). "" if safe."""
    lo, hi, _ = model.arm_limits()
    lo, hi = lo + limits.joint_limit_margin, hi - limits.joint_limit_margin
    if np.any(motion.q < lo - 1e-9) or np.any(motion.q > hi + 1e-9):
        out = sorted({int(i) for i in np.where((motion.q < lo) | (motion.q > hi))[1]})
        return "outside joint limits (with margin): " + ", ".join(f"fr3_joint{i + 1}" for i in out)
    last = None
    for k, q in enumerate(motion.q):
        if k < len(motion.q) - 1 and last is not None and np.max(np.abs(q - last)) < step:
            continue
        last = q
        problem = check_configuration(model, q, finger, limits, pairs)
        if problem:
            return problem
    return ""

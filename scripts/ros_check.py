"""End-to-end ROS 2 check against a running twin (./run.sh ros-check).

Uses Isaac Sim's bundled rclpy with the same RMW / domain as the twin. Verifies that
/clock, /isaac/joint_states and /isaac/tf are being published, then (unless --listen-only)
sends a small position command on /isaac/joint_command, checks the simulated arm
reaches it, and returns it to where it started. Only simulation topics are touched.
"""

import argparse
import math
import os
import sys
import time

import rclpy
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from twin.config import load_config  # noqa: E402

ARM = [f"fr3_joint{i}" for i in range(1, 8)]
OFFSET = {"fr3_joint1": 0.4, "fr3_joint2": 0.2, "fr3_joint4": 0.3, "fr3_joint6": -0.2, "fr3_joint7": 0.3}


class Probe(Node):
    def __init__(self, ns: str, topics: dict):
        super().__init__("twin_ros_check")
        self.state: JointState | None = None
        self.clock: Clock | None = None
        self.frames: set[str] = set()
        self.n_state = 0
        self.base = None
        self.create_subscription(JointState, f"{ns}/{topics['joint_states']}", self._on_state, 10)
        self.create_subscription(Clock, "/clock", lambda m: setattr(self, "clock", m), 10)
        self.create_subscription(TFMessage, f"{ns}/{topics['tf']}", self._on_tf, 10)
        self.cmd = self.create_publisher(JointState, f"{ns}/{topics['joint_command']}", 10)

    def _on_state(self, msg: JointState) -> None:
        self.state = msg
        self.n_state += 1

    def _on_tf(self, msg: TFMessage) -> None:
        for t in msg.transforms:
            self.frames.add(t.child_frame_id)
            if t.child_frame_id == "base":
                self.base = t.transform

    def positions(self) -> dict[str, float]:
        return dict(zip(self.state.name, self.state.position)) if self.state else {}

    def spin_for(self, seconds: float, until=lambda: False) -> bool:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if until():
                return True
        return until()

    def command(self, target: dict[str, float]) -> None:
        msg = JointState()
        msg.name = list(target)
        msg.position = [float(v) for v in target.values()]
        self.cmd.publish(msg)


def check_mirror(node: Probe, topics: list, timeout: float) -> bool:
    """Record the real and simulated arm joints, report rate, latency and tracking error."""
    real, sim = [], []
    seen = set()

    def on_real(topic, m):
        pos = dict(zip(m.name, m.position))
        if all(j in pos for j in ARM):  # arm messages only (gripper topics carry fingers)
            seen.add(topic)
            real.append((time.monotonic(), pos))

    for topic in topics:
        node.create_subscription(JointState, topic, lambda m, t=topic: on_real(t, m), 50)
    if not node.spin_for(timeout, lambda: len(real) > 0):
        print(f"[check] FAIL: no arm joint states on {topics} within {timeout}s "
              "(fr3_state_publisher or franka_ros2 running on rebelfranka?)")
        return False
    topic = ", ".join(sorted(seen))
    t0 = time.monotonic()
    while time.monotonic() - t0 < 8.0:
        rclpy.spin_once(node, timeout_sec=0.01)
        if node.state is not None and (not sim or sim[-1][1] is not node.state):
            sim.append((time.monotonic(), node.state))
    real = [r for r in real if r[0] >= t0]
    print(f"[check] {topic}: {len(real) / 8.0:.0f} Hz from the robot side")
    if len(real) < 10 or len(sim) < 10:
        print("[check] FAIL: too few samples to compare")
        return False
    rt = [r[0] for r in real]

    def real_at(t: float) -> dict:
        i = max(0, min(len(rt) - 1, next((k for k, v in enumerate(rt) if v > t), len(rt)) - 1))
        return real[i][1]

    def errors(lag: float) -> list:
        out = []
        for t, msg in sim[len(sim) // 5:]:  # skip the first samples while the sim catches up
            ref = real_at(t - lag)
            pos = dict(zip(msg.name, msg.position))
            out.append(max(abs(pos[j] - ref[j]) for j in ARM if j in ref))
        return out

    best = min((sum(errors(l)) / len(errors(l)), l) for l in [k * 0.005 for k in range(0, 41)])
    raw = errors(0.0)
    print(f"[check] mirror: max arm error {max(raw):.4f} rad (mean {sum(raw) / len(raw):.4f}); "
          f"best match at {best[1] * 1000:.0f} ms lag, mean error {best[0]:.4f} rad")
    return max(raw) < 0.05


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--listen-only", action="store_true", help="only check published topics; send no command")
    parser.add_argument("--timeout", type=float, default=30.0)
    parser.add_argument("--tolerance", type=float, default=0.01, help="rad / m")
    parser.add_argument("--mirror", action="store_true",
                        help="check that the sim follows the real robot's joint states (ros2.mirror.topic); sends no command")
    args = parser.parse_args()

    ros = load_config()["ros2"]
    ns = "/" + ros["namespace"].strip("/")
    rclpy.init()
    node = Probe(ns, ros["topics"])
    print(f"[check] domain {os.environ.get('ROS_DOMAIN_ID')} | {os.environ.get('RMW_IMPLEMENTATION')}")
    ok = True

    if not node.spin_for(args.timeout, lambda: node.state is not None and node.frames and (node.clock or not ros["publish_clock"])):
        print(f"[check] FAIL: no data within {args.timeout}s (joint_states={node.state is not None}, "
              f"tf={bool(node.frames)}, clock={node.clock is not None}). Is ./run.sh running?")
        return 1
    def sim_time() -> float:
        return node.clock.clock.sec + node.clock.clock.nanosec * 1e-9 if node.clock else 0.0

    node.spin_for(3.0)  # let startup settle
    t0, n0, s0 = time.monotonic(), node.n_state, sim_time()
    node.spin_for(5.0)
    wall = time.monotonic() - t0
    rate = (node.n_state - n0) / wall
    if node.clock:
        rtf = (sim_time() - s0) / wall
        print(f"[check] real-time factor {rtf:.2f} (sim seconds per wall second)")
        if not 0.9 <= rtf <= 1.1:
            print("[check] FAIL: simulation is not running in real time")
            ok = False
    print(f"[check] {ns}/{ros['topics']['joint_states']}: {rate:.0f} Hz, joints {list(node.state.name)}")
    print(f"[check] {ns}/{ros['topics']['tf']}: {len(node.frames)} frames, e.g. {sorted(node.frames)[:4]} ...")
    if node.base:
        b = node.base
        yaw = 2 * math.atan2(b.rotation.z, b.rotation.w)
        print(f"[check] robot base in world: xyz=({b.translation.x:.3f}, {b.translation.y:.3f}, {b.translation.z:.3f}) "
              f"yaw={math.degrees(yaw):.1f} deg")
    if node.clock:
        print(f"[check] /clock: sim time {node.clock.clock.sec + node.clock.clock.nanosec * 1e-9:.2f} s")
    missing = [j for j in ARM + ["fr3_finger_joint1"] if j not in node.positions()]
    if missing:
        print(f"[check] FAIL: joints missing from joint_states: {missing}")
        ok = False

    if args.mirror and ok:
        ok &= check_mirror(node, ros["mirror"]["topics"], args.timeout)
    elif not args.listen_only and ok:
        start = {j: node.positions()[j] for j in ARM + ["fr3_finger_joint1"]}
        target = {j: start[j] + OFFSET.get(j, 0.0) for j in ARM}
        target["fr3_finger_joint1"] = 0.02 if start["fr3_finger_joint1"] > 0.03 else 0.04
        for label, goal in (("move", target), ("return", start)):
            t_cmd = time.monotonic()
            reached = False
            while time.monotonic() - t_cmd < 10.0 and not reached:
                node.command(goal)
                reached = node.spin_for(0.1, lambda: all(abs(node.positions()[j] - v) < args.tolerance for j, v in goal.items()))
            err = max(abs(node.positions()[j] - v) for j, v in goal.items())
            print(f"[check] {label}: {'reached' if reached else 'NOT reached'} in {time.monotonic() - t_cmd:.2f} s "
                  f"(max error {err:.4f})")
            ok &= reached

    print("[check] PASS" if ok else "[check] FAIL")
    node.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())

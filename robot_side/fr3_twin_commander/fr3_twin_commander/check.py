"""Exercise a running fr3_twin_commander: plan a small move, arm, execute, check the result.

  ros2 run fr3_twin_commander check                 # plan 5 cm up + back, against the commander's dry run
  ros2 run fr3_twin_commander check --expect-motion # also require the motion to happen (mock robot only!)
  ros2 run fr3_twin_commander check --plan-only     # plan only, never arm or execute
  ros2 run fr3_twin_commander check --follow [--expect-motion]   # live follow instead (mock robot only!)

Also checks that unsafe goals are rejected (through the table, outside joint limits).
"""

import argparse
import json
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

from .kinematics import ARM_JOINTS, FR3Model

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class Client(Node):
    def __init__(self, ns: str):
        super().__init__("twin_commander_check")
        self.status = None
        self.create_subscription(String, f"{ns}/status", lambda m: setattr(self, "status", json.loads(m.data)), LATCHED)
        self.goal_pub = self.create_publisher(JointState, f"{ns}/goal", 1)
        self.arm = self.create_client(SetBool, f"{ns}/arm")
        self.execute = self.create_client(Trigger, f"{ns}/execute")
        self.stop = self.create_client(Trigger, f"{ns}/stop")
        self.follow = self.create_client(SetBool, f"{ns}/follow")
        self.follow_pub = self.create_publisher(JointState, f"{ns}/follow_goal", 1)

    def stream(self, targets, finger=None, rate=30.0):
        """Publish live targets at `rate` (the last one is repeated by stream_hold)."""
        for q in targets:
            msg = JointState(name=list(ARM_JOINTS), position=[float(v) for v in q])
            if finger is not None:
                msg.name.append("fr3_finger_joint1")
                msg.position.append(float(finger))
            self.follow_pub.publish(msg)
            self.spin_until(lambda: False, 1.0 / rate)

    def stream_hold(self, q, seconds, finger=None, until=None):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.stream([q], finger)
            if until is not None and until():
                return True
        return until() if until is not None else True

    def spin_until(self, cond, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if cond():
                return True
        return False

    def call(self, client, req, timeout=5.0):
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f"service {client.srv_name} not available")
        future = client.call_async(req)
        self.spin_until(future.done, timeout)
        return future.result()

    def plan(self, goal_id, q, finger=None):
        # A message published before discovery has matched the commander's subscription is lost.
        self.spin_until(lambda: self.goal_pub.get_subscription_count() > 0, 10.0)
        msg = JointState(name=list(ARM_JOINTS), position=[float(v) for v in q])
        if finger is not None:
            msg.name.append("fr3_finger_joint1")
            msg.position.append(float(finger))
        msg.header.frame_id = goal_id
        msg.header.stamp = self.get_clock().now().to_msg()
        self.goal_pub.publish(msg)
        ok = self.spin_until(lambda: self.status and (self.status.get("last_plan") or {}).get("id") == goal_id, 10.0)
        return self.status["last_plan"] if ok else None


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--ns", default="/twin_commander")
    parser.add_argument("--expect-motion", action="store_true", help="require real execution (use with mock_robot only)")
    parser.add_argument("--plan-only", action="store_true")
    parser.add_argument("--follow", action="store_true", help="test live follow instead of plan / execute")
    parser.add_argument("--urdf", default=None)
    args, ros_args = parser.parse_known_args()
    rclpy.init(args=ros_args)
    node = Client(args.ns)
    ok = True

    def check(cond, text):
        nonlocal ok
        print(("PASS " if cond else "FAIL ") + text)
        ok &= bool(cond)

    if not node.spin_until(lambda: node.status and node.status.get("robot_q"), 15.0):
        print(f"FAIL no status with robot joints from {args.ns} (commander running? robot joint states?)")
        return 1
    st = node.status
    print(f"commander: state={st['state']} dry_run={st['dry_run']} robot_state_age={st['robot_state_age']}")
    if args.expect_motion and st["dry_run"]:
        print("FAIL --expect-motion needs a commander with dry_run:=false")
        return 1
    q0 = np.array(st["robot_q"])

    if args.urdf:
        model = FR3Model.from_urdf(args.urdf)
    else:
        from ament_index_python.packages import get_package_share_directory
        import os
        model = FR3Model.from_urdf(os.path.join(get_package_share_directory("fr3_twin_commander"), "urdf", "fr3.urdf"))
    up = model.tcp(q0)
    up[2, 3] += 0.05
    q_up, err, _ = model.ik(up, q0)
    if args.follow:
        follow_test(node, model, q0, args.expect_motion, check)
        print("PASS" if ok else "FAIL")
        node.destroy_node()
        rclpy.try_shutdown()
        return 0 if ok else 1

    r = node.plan("check-table", model.ik(np.block([[model.tcp(q0)[:3, :3], np.array([[0.40], [0.0], [-0.02]])],
                                                    [np.zeros((1, 3)), np.ones((1, 1))]]), q0)[0])
    check(r is not None and not r["ok"], f"goal below the table is rejected: {r and r.get('reason')}")
    r = node.plan("check-limits", q0 + np.array([0, 0, 0, 5.0, 0, 0, 0]))
    check(r is not None and not r["ok"], f"goal outside joint limits is rejected: {r and r.get('reason')}")
    r = node.plan("check-up", q_up)
    check(r is not None and r["ok"], f"5 cm up is accepted: {r}")
    if args.plan_only or not ok:
        print("PASS" if ok else "FAIL")
        return 0 if ok else 1

    res = node.call(node.execute, Trigger.Request())
    check(not res.success and "not armed" in res.message, f"execute while disarmed is refused: {res.message}")
    res = node.call(node.arm, SetBool.Request(data=True))
    check(res.success, f"arm: {res.message}")
    node.plan("check-up-armed", q_up)
    res = node.call(node.execute, Trigger.Request())
    check(res.success, f"execute: {res.message}")
    if args.expect_motion:
        moving = node.spin_until(lambda: node.status["state"] == "executing", 3.0)
        done = node.spin_until(lambda: node.status["state"] == "armed", 30.0)
        q = np.array(node.status["robot_q"])
        check(moving and done and np.max(np.abs(q - q_up)) < 0.01,
              f"robot reached the goal (error {np.max(np.abs(q - q_up)):.4f} rad): {node.status['message']}")
        r = node.plan("check-back", q0, finger=0.02)
        res = node.call(node.execute, Trigger.Request())
        check(res.success, f"execute back + gripper: {res.message}")
        node.spin_until(lambda: node.status["state"] == "executing", 3.0)
        done = node.spin_until(lambda: node.status["state"] == "armed", 30.0)
        node.spin_until(lambda: False, 0.5)
        q = np.array(node.status["robot_q"])
        check(done and np.max(np.abs(q - q0)) < 0.01 and abs((node.status["finger"] or 0) - 0.02) < 1e-3,
              f"back at the start with the gripper at 40 mm: {node.status['message']}")
        # Stop during a motion
        node.plan("check-stop", q_up)
        node.call(node.execute, Trigger.Request())
        node.spin_until(lambda: False, 0.5)
        res = node.call(node.stop, Trigger.Request())
        node.spin_until(lambda: False, 0.5)
        check(res.success and node.status["state"] == "disarmed", f"stop mid-motion: {res.message} / {node.status['message']}")
        node.plan("check-home", np.array(node.status["robot_q"]) * 0 + q0, finger=0.04)
        node.call(node.arm, SetBool.Request(data=True))
        node.call(node.execute, Trigger.Request())
        node.spin_until(lambda: node.status["state"] == "executing", 3.0)
        node.spin_until(lambda: node.status["state"] == "armed", 30.0)
    node.call(node.arm, SetBool.Request(data=False))
    print("PASS" if ok else "FAIL")
    node.destroy_node()
    rclpy.try_shutdown()
    return 0 if ok else 1


def tcp_line(model, q_start, dz, steps):
    """Joint targets moving the TCP straight up/down by dz in `steps` steps (IK, seeded along the way)."""
    start, out, q = model.tcp(q_start), [], np.array(q_start)
    for k in range(1, steps + 1):
        t = start.copy()
        t[2, 3] += dz * k / steps
        q = model.ik(t, q)[0]
        out.append(q)
    return out


def follow_test(node, model, q0, expect_motion, check):
    finger0 = node.status.get("finger") or 0.04
    res = node.call(node.follow, SetBool.Request(data=True))
    check(res.success and node.spin_until(lambda: node.status.get("follow"), 2.0), f"live follow on: {res.message}")
    r = node.plan("check-follow-plan", q0)
    check(r is not None and not r["ok"] and "live follow" in r["reason"], f"plans are refused in follow mode: {r and r['reason']}")
    node.spin_until(lambda: node.follow_pub.get_subscription_count() > 0, 10.0)
    node.stream_hold(q0 + np.array([0.1, 0, 0, 0, 0, 0, 0]), 0.3, finger0)
    res = node.call(node.arm, SetBool.Request(data=True))
    check(not res.success and "away" in res.message, f"arming with the target off the robot is refused: {res.message}")
    node.stream_hold(q0, 0.3, finger0)
    res = node.call(node.arm, SetBool.Request(data=True))
    check(res.success and node.spin_until(lambda: node.status["state"] == "following", 2.0), f"arm: {res.message}")
    sent0 = node.status.get("follow_sent", 0)

    # 5 cm up in 1.5 s (faster than the 0.1 m/s cap: the robot trails), gripper to 60 mm.
    path = tcp_line(model, q0, 0.05, 45)
    node.stream(path, 0.03)
    reached = node.stream_hold(path[-1], 6.0, 0.03,
                               until=lambda: np.max(np.abs(np.array(node.status["robot_q"]) - path[-1])) < 0.005
                               and abs((node.status["finger"] or 0) - 0.03) < 1e-3)
    q = np.array(node.status["robot_q"])
    st = node.status
    if expect_motion:
        check(reached, f"robot followed 5 cm up and the gripper to 60 mm (joint error {np.max(np.abs(q - path[-1])):.4f} rad, "
                       f"gripper {2 * (st['finger'] or 0) * 1000:.0f} mm, {st['follow_sent'] - sent0} motions sent)")
    else:
        check(st["state"] == "following" and st["follow_sent"] > sent0 and not st["follow_blocked"],
              f"dry run: targets accepted ({st['follow_sent'] - sent0} motions computed, none sent): {st['message']}")

    # Down towards the table top: the target must be blocked before the hand reaches it.
    z = model.tcp(path[-1])[2, 3]
    down = tcp_line(model, path[-1], -(z + 0.02), 120)
    node.stream(down, 0.03)
    node.stream_hold(down[-1], 2.0, 0.03, until=lambda: "table" in (node.status.get("follow_blocked") or ""))
    st = node.status
    q = np.array(st["robot_q"])
    low = min(float(model.world_points(q, st["finger"] or 0.04)[link][:, 2].min()) for link in ("fr3_hand", "fr3_leftfinger"))
    check("table" in (st.get("follow_blocked") or "") and st["state"] == "following",
          f"target through the table is not followed: {st.get('follow_blocked')}")
    if expect_motion:
        node.stream_hold(down[-1], 4.0, 0.03)
        q = np.array(node.status["robot_q"])
        low = min(float(model.world_points(q, 0.03)[link][:, 2].min()) for link in ("fr3_hand", "fr3_leftfinger"))
        check(low > 0.005, f"the robot stopped above the table (lowest hand point {low * 1000:.0f} mm)")

    # Back up, then the twin goes silent: brake and disarm.
    back = tcp_line(model, q, 0.10, 30)
    node.stream(back, finger0)
    node.stream_hold(back[-1], 0.5, finger0)
    gone = node.spin_until(lambda: node.status["state"] == "disarmed", 2.0)
    check(gone and "no target" in node.status["message"], f"twin silent -> braked and disarmed: {node.status['message']}")
    if expect_motion:
        node.spin_until(lambda: False, 1.0)
        q1 = np.array(node.status["robot_q"])
        node.spin_until(lambda: False, 0.5)
        check(np.max(np.abs(np.array(node.status["robot_q"]) - q1)) < 1e-4, "robot at rest after braking")
    res = node.call(node.follow, SetBool.Request(data=False))
    check(res.success and node.spin_until(lambda: not node.status.get("follow"), 2.0), f"live follow off: {res.message}")
    if expect_motion:  # back to the start with a planned move
        node.plan("check-follow-home", q0, finger=finger0)
        node.call(node.arm, SetBool.Request(data=True))
        node.call(node.execute, Trigger.Request())
        node.spin_until(lambda: node.status["state"] == "executing", 3.0)
        node.spin_until(lambda: node.status["state"] == "armed", 30.0)
        node.call(node.arm, SetBool.Request(data=False))


if __name__ == "__main__":
    sys.exit(main())

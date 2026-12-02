"""Offline stand-in for franka_ros2 (TESTING ONLY, never talks to a robot).

Provides the interfaces fr3_twin_commander uses, so the whole twin -> commander -> controller
chain can be exercised without hardware:
  /franka/joint_states, /franka_gripper/joint_states       (sensor_msgs/JointState)
  /fr3_arm_controller/follow_joint_trajectory               (control_msgs/FollowJointTrajectory)
  /fr3_arm_controller/joint_trajectory                      (trajectory_msgs/JointTrajectory, live follow)
  /controller_manager/list_controllers                      (fr3_arm_controller "active", or --controller-state;
                                                             gravity_compensation_example_controller "inactive")
  /controller_manager/switch_controller                     (STRICT: refuses unknown / not-active-to-stop names)
  /franka_gripper/gripper_action                            (control_msgs/GripperCommand)
  /franka_robot_state_broadcaster/{external_joint_torques, measured_joint_states, external_wrench_in_base_frame}
                                                            (values set by tests on /mock_fr3/...)
  /fr3_haptic_controller/status                             (from the twin's /fr3_haptic_controller/error)
Trajectories are followed by interpolating their points; the gripper moves at 50 mm/s. Like
ros2_controllers' JTC (jazzy), a topic trajectory replaces the current one, is blended in from
the current position, and is refused if it is empty or its last point has nonzero velocity.
With --controller-state inactive it behaves like a controller that failed to start (robot
"User stopped"): goals are refused and topic trajectories ignored.

It refuses to start on ROS domain 0 (the lab robot's domain) unless --allow-domain-0 is given,
so its fake joint states cannot be mistaken for the real robot's.
"""

import argparse
import os
import sys
import threading
import time

import numpy as np
import rclpy
from control_msgs.action import FollowJointTrajectory, GripperCommand
from controller_manager_msgs.msg import ControllerState
from controller_manager_msgs.srv import ListControllers, SwitchController
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import WrenchStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, Float64MultiArray
from trajectory_msgs.msg import JointTrajectory

from .kinematics import ARM_JOINTS

READY = [0.0, -0.785398, 0.0, -2.356194, 0.0, 1.570796, 0.785398]


class MockRobot(Node):
    def __init__(self, rate: float, controller_state: str = "active"):
        super().__init__("mock_fr3")
        self.controllers = {"fr3_arm_controller": controller_state, "gravity_compensation_example_controller": "inactive",
                            "fr3_haptic_controller": "inactive"}
        self.q = np.array(READY)
        self.finger = 0.04
        self.lock = threading.Lock()
        group = ReentrantCallbackGroup()
        self.arm_pub = self.create_publisher(JointState, "/franka/joint_states", 10)
        self.grip_pub = self.create_publisher(JointState, "/franka_gripper/joint_states", 10)
        self.create_timer(1.0 / rate, self._publish_arm, callback_group=group)
        self.create_timer(1.0 / 30.0, self._publish_gripper, callback_group=group)
        accept = lambda goal: GoalResponse.ACCEPT if self.controller_state == "active" else GoalResponse.REJECT  # noqa: E731
        self.create_service(ListControllers, "/controller_manager/list_controllers", self._list, callback_group=group)
        self.create_service(SwitchController, "/controller_manager/switch_controller", self._switch, callback_group=group)
        cancel = lambda goal: CancelResponse.ACCEPT  # noqa: E731
        ActionServer(self, FollowJointTrajectory, "/fr3_arm_controller/follow_joint_trajectory", self._follow,
                     goal_callback=accept, cancel_callback=cancel, callback_group=group)
        # franka_gripper is its own node: it does not depend on the arm controllers.
        ActionServer(self, GripperCommand, "/franka_gripper/gripper_action", self._grip,
                     goal_callback=lambda goal: GoalResponse.ACCEPT, cancel_callback=cancel, callback_group=group)
        self.topic_traj = None  # (receipt time, start time, times[], points[]) in ROS seconds
        self.topic_count = 0
        self.create_subscription(JointTrajectory, "/fr3_arm_controller/joint_trajectory", self._on_traj, 10,
                                 callback_group=group)
        self.create_timer(0.002, self._step_topic, callback_group=group)
        # fr3_haptic_controller stand-in: status [gain, scale, fresh, max|error|, max|tau|, guard] from the twin's error
        self.haptic_error, self.haptic_time, self.haptic_scale = None, 0.0, 1.0
        self.create_subscription(JointState, "/fr3_haptic_controller/error", self._on_haptic_error, 1, callback_group=group)
        self.create_subscription(Float64, "/fr3_haptic_controller/stiffness_scale", self._on_haptic_scale,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                            durability=DurabilityPolicy.TRANSIENT_LOCAL), callback_group=group)
        self.haptic_pub = self.create_publisher(Float64MultiArray, "/fr3_haptic_controller/status", 1)
        self.create_timer(0.05, self._publish_haptic, callback_group=group)
        # franka_robot_state_broadcaster stand-in (Forces overlay): values set through /mock_fr3/... (tests)
        self.ext_torques, self.measured_efforts, self.ext_force = np.zeros(7), np.zeros(7), np.zeros(3)
        self.create_subscription(JointState, "/mock_fr3/external_joint_torques",
                                 lambda m: setattr(self, "ext_torques", np.array(m.effort[:7])), 1, callback_group=group)
        self.create_subscription(JointState, "/mock_fr3/measured_efforts",
                                 lambda m: setattr(self, "measured_efforts", np.array(m.effort[:7])), 1, callback_group=group)
        self.create_subscription(WrenchStamped, "/mock_fr3/external_wrench",
                                 lambda m: setattr(self, "ext_force", np.array([m.wrench.force.x, m.wrench.force.y, m.wrench.force.z])),
                                 1, callback_group=group)
        b = "/franka_robot_state_broadcaster"
        self.ext_pub = self.create_publisher(JointState, f"{b}/external_joint_torques", 1)
        self.measured_pub = self.create_publisher(JointState, f"{b}/measured_joint_states", 1)
        self.wrench_pub = self.create_publisher(WrenchStamped, f"{b}/external_wrench_in_base_frame", 1)
        self.create_timer(1.0 / 30.0, self._publish_state, callback_group=group)
        self.get_logger().warning("MOCK FR3 running: these joint states are SIMULATED.")

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_haptic_error(self, msg: JointState):
        self.haptic_error, self.haptic_time = np.array(msg.position[:7]), time.monotonic()

    def _on_haptic_scale(self, msg: Float64):
        self.haptic_scale = float(msg.data)

    def _publish_haptic(self):
        if self.controllers["fr3_haptic_controller"] != "active":
            return
        fresh = self.haptic_error is not None and time.monotonic() - self.haptic_time < 0.25
        e = float(np.max(np.abs(self.haptic_error))) if fresh else 0.0
        guard = fresh and e > 0.35
        gain = self.haptic_scale if fresh and not guard else 0.0
        tau = min(20.0, gain * 100.0 * max(0.0, e - 0.01))
        self.haptic_pub.publish(Float64MultiArray(data=[gain, self.haptic_scale, float(fresh), e, tau, float(guard)]))

    def _publish_state(self):
        stamp = self.get_clock().now().to_msg()
        with self.lock:
            q = self.q.tolist()
        for pub, effort in ((self.ext_pub, self.ext_torques), (self.measured_pub, self.measured_efforts)):
            msg = JointState(name=list(ARM_JOINTS), position=q, velocity=[0.0] * 7, effort=[float(v) for v in effort])
            msg.header.stamp = stamp
            pub.publish(msg)
        w = WrenchStamped()
        w.header.stamp, w.header.frame_id = stamp, "fr3_link0"
        w.wrench.force.x, w.wrench.force.y, w.wrench.force.z = map(float, self.ext_force)
        self.wrench_pub.publish(w)

    @property
    def controller_state(self) -> str:
        return self.controllers["fr3_arm_controller"]

    def _list(self, request, response):
        response.controller = [ControllerState(name=name, state=state) for name, state in self.controllers.items()]
        return response

    def _switch(self, request, response):
        names = list(request.activate_controllers) + list(request.deactivate_controllers)
        bad = [n for n in names if n not in self.controllers]
        bad += [n for n in request.deactivate_controllers if self.controllers.get(n) != "active"]
        bad += [n for n in request.activate_controllers if self.controllers.get(n) != "inactive"]
        response.ok = not bad
        if bad:
            self.get_logger().error(f"switch refused: {bad}")
            return response
        for n in request.deactivate_controllers:
            self.controllers[n] = "inactive"
        for n in request.activate_controllers:
            self.controllers[n] = "active"
        if self.controllers["fr3_arm_controller"] != "active":
            with self.lock:
                self.topic_traj = None  # a deactivated JTC stops following
        self.get_logger().info(f"controllers: {self.controllers}")
        return response

    def _on_traj(self, msg: JointTrajectory):
        if not msg.points:
            return self.get_logger().error("Empty trajectory received.")  # as JTC
        if self.controller_state != "active":
            return
        if sorted(msg.joint_names) != sorted(ARM_JOINTS):
            return self.get_logger().error(f"refused trajectory: joints {msg.joint_names}")
        if any(abs(v) > 1e-9 for v in msg.points[-1].velocities):
            return self.get_logger().error("refused trajectory: nonzero velocity at the end (JTC rejects this too)")
        index = [msg.joint_names.index(j) for j in ARM_JOINTS]
        now = self._now()
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        start = stamp if stamp > 0 else now
        times = np.array([start + p.time_from_start.sec + p.time_from_start.nanosec * 1e-9 for p in msg.points])
        points = np.array([[p.positions[i] for i in index] for p in msg.points])
        with self.lock:
            self.topic_traj = (now, self.q.copy(), times, points)
            self.topic_count += 1

    def _step_topic(self):
        with self.lock:
            if self.topic_traj is None:
                return
            t_recv, q_recv, times, points = self.topic_traj
            t = self._now()
            if t < times[0]:  # blend from where the robot was when the trajectory arrived
                a = (t - t_recv) / max(times[0] - t_recv, 1e-6)
                self.q = (1 - a) * q_recv + a * points[0]
            else:
                self.q = np.array([np.interp(t, times, points[:, k]) for k in range(7)])
                if t >= times[-1]:
                    self.topic_traj = None

    def _publish_arm(self):
        with self.lock:
            msg = JointState(name=list(ARM_JOINTS), position=self.q.tolist(), velocity=[0.0] * 7, effort=[0.0] * 7)
        msg.header.stamp = self.get_clock().now().to_msg()
        self.arm_pub.publish(msg)

    def _publish_gripper(self):
        msg = JointState(name=["fr3_finger_joint1", "fr3_finger_joint2"], position=[self.finger, self.finger])
        msg.header.stamp = self.get_clock().now().to_msg()
        self.grip_pub.publish(msg)

    def _follow(self, handle):
        traj = handle.request.trajectory
        index = [traj.joint_names.index(j) for j in ARM_JOINTS]
        times = np.array([0.0] + [p.time_from_start.sec + p.time_from_start.nanosec * 1e-9 for p in traj.points])
        with self.lock:
            q0 = self.q.copy()
        points = np.array([q0] + [[p.positions[i] for i in index] for p in traj.points])
        self.get_logger().info(f"executing {len(traj.points)} points over {times[-1]:.2f} s")
        start = time.monotonic()
        result = FollowJointTrajectory.Result()
        while True:
            t = time.monotonic() - start
            if handle.is_cancel_requested:
                handle.canceled()
                self.get_logger().info("trajectory cancelled: holding")
                return result
            q = np.array([np.interp(t, times, points[:, k]) for k in range(7)])
            with self.lock:
                self.q = q
            if t >= times[-1]:
                break
            time.sleep(0.002)
        handle.succeed()
        result.error_code = 0
        return result

    def _grip(self, handle):
        target = handle.request.command.position
        while abs(self.finger - target) > 1e-4:
            if handle.is_cancel_requested:
                handle.canceled()
                return GripperCommand.Result(position=self.finger)
            step = np.clip(target - self.finger, -0.025 * 0.01, 0.025 * 0.01)  # 25 mm/s per finger
            self.finger += step
            time.sleep(0.01)
        handle.succeed()
        return GripperCommand.Result(position=self.finger, reached_goal=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--rate", type=float, default=250.0, help="arm joint state rate (Hz)")
    parser.add_argument("--allow-domain-0", action="store_true")
    parser.add_argument("--controller-state", default="active", help="fr3_arm_controller state to report (e.g. inactive)")
    args, ros_args = parser.parse_known_args()
    if os.environ.get("ROS_DOMAIN_ID", "0") in ("", "0") and not args.allow_domain_0:
        sys.exit("mock_robot: refusing to run on ROS domain 0 (the real robot's). Set ROS_DOMAIN_ID to a test domain.")
    rclpy.init(args=ros_args)
    node = MockRobot(args.rate, args.controller_state)
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

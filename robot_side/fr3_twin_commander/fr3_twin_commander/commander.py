"""fr3_twin_commander: the only path from the Isaac Sim twin to the real FR3.

The twin proposes a goal; this node plans it from the robot's MEASURED state, checks it, and
publishes the plan for the twin to preview. Motion happens only when all of these hold:

  * the node was started with dry_run:=false (default true: it then never creates an action
    client, so it cannot command anything),
  * it is armed (~/arm, SetBool; disarms itself after arm_timeout idle seconds, on Stop and on any fault),
  * Execute (~/execute, Trigger) refers to the latest plan, which is younger than plan_timeout,
  * the robot is still where the plan starts (start_tolerance) and its joint states are fresh.

Execution sends the plan to franka_ros2's fr3_arm_controller (FollowJointTrajectory), then the
gripper goal to franka_gripper (GripperCommand). While moving, the measured joints are compared
with the plan; a deviation beyond tracking_tolerance or stale joint states cancels the motion.
~/stop cancels at any time. A software stop is not a safety function: keep the robot's own
stop device and safety configuration in place.

Live follow (~/follow true, then ~/arm): the twin streams its target on ~/follow_goal (30 Hz).
Arming requires that target to be at the robot (follow_arm_tolerance), so arming never moves it.
While "following", every follow_rate tick the newest target is turned into a smooth motion from
the current commanded state (follow.py), checked pose by pose like a plan, and streamed to
fr3_arm_controller's joint_trajectory topic; a target that fails a check is not followed (the
robot finishes the last checked motion and stops) and is reported as follow_blocked. A target
further than follow_max_lead from the commanded joints is approached in steps; one that jumps
more than follow_max_jump (IK flip, slider click) is refused. The robot brakes and the commander
disarms when targets stop arriving (follow_timeout), on Stop / disarm / follow off, on stale
joint states, and when the robot deviates from the commanded motion (tracking_tolerance).

Interfaces (namespace ~ = /twin_commander):
  ~/goal     sensor_msgs/JointState        in   fr3_joint1..7 (+ optional fr3_finger_joint1, per finger, m)
  ~/plan     trajectory_msgs/JointTrajectory out (transient local) accepted plan; header.frame_id = goal id
  ~/status   std_msgs/String (JSON)        out  (transient local, 2 Hz and on every change)
  ~/arm      std_srvs/SetBool; ~/execute, ~/stop  std_srvs/Trigger
  ~/follow   std_srvs/SetBool              live follow mode on / off (disarms)
  ~/follow_goal sensor_msgs/JointState     in   live target, same fields as ~/goal
"""

from __future__ import annotations

import json
import os
import signal
import time

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration
from rclpy.duration import Duration as RosDuration
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from .follow import Motion, braking, check_motion, predict, rest
from .kinematics import ARM_JOINTS, FINGER_JOINT, FR3Model, self_collision_pairs
from .planner import Limits, Plan, plan_at, plan_motion

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def _duration(seconds: float) -> Duration:
    return Duration(sec=int(seconds), nanosec=int(round((seconds - int(seconds)) * 1e9)))


class Commander(Node):
    def __init__(self):
        super().__init__("twin_commander")
        p = self.declare_parameter
        self.dry_run = p("dry_run", True).value
        self.arm_action = p("arm_action", "/fr3_arm_controller/follow_joint_trajectory").value
        self.controller_name = p("controller_name", "fr3_arm_controller").value
        self.controller_manager = p("controller_manager", "/controller_manager").value
        self.gripper_action = p("gripper_action", "/franka_gripper/gripper_action").value
        topics = p("joint_state_topics", ["/franka/joint_states", "/franka_gripper/joint_states"]).value
        self.state_timeout = p("state_timeout", 0.5).value
        self.plan_timeout = p("plan_timeout", 120.0).value
        self.arm_timeout = p("arm_timeout", 300.0).value
        self.start_tolerance = p("start_tolerance", 0.01).value
        self.tracking_tolerance = p("tracking_tolerance", 0.10).value
        self.gripper_max_effort = p("gripper_max_effort", 20.0).value
        self.follow_topic = p("follow_topic", "/fr3_arm_controller/joint_trajectory").value
        self.follow_rate = p("follow_rate", 10.0).value
        self.follow_timeout = p("follow_timeout", 0.5).value
        self.follow_arm_tolerance = p("follow_arm_tolerance", 0.02).value
        self.follow_max_lead = p("follow_max_lead", 0.6).value
        self.follow_max_jump = p("follow_max_jump", 1.0).value
        self.follow_brake_acc = p("follow_brake_acc", 2.0).value
        self.follow_check_step = p("follow_check_step", 0.04).value
        self.follow_gripper_deadband = p("follow_gripper_deadband", 0.002).value
        defaults = Limits()
        self.limits = Limits(**{
            name: (tuple(p(name, list(value)).value) if isinstance(value, tuple) else p(name, value).value)
            for name, value in defaults.__dict__.items()
        })
        share = get_package_share_directory("fr3_twin_commander")
        urdf = p("urdf", os.path.join(share, "urdf", "fr3.urdf")).value
        srdf = p("srdf", os.path.join(share, "urdf", "fr3.srdf")).value
        self.model = FR3Model.from_urdf(urdf)
        self.pairs = self_collision_pairs(srdf, [f"fr3_link{i}" for i in range(8)] + ["fr3_hand"])

        self.q = None
        self.q_time = 0.0
        self.finger = None
        self.finger_time = 0.0
        self.state = "disarmed"
        self.plan: Plan | None = None          # the executable plan (used once)
        self.plan_id = ""
        self.last_plan: dict | None = None     # outcome of the latest goal, for the twin
        self.plan_time = 0.0
        self.message = "started" + (" in DRY RUN (cannot move the robot)" if self.dry_run else "")
        self.armed_since = 0.0
        self.exec_start = None
        self.arm_goal = None
        self.gripper_goal = None
        self.last_activity = time.monotonic()
        self.controller_state = None           # fr3_arm_controller's state from the controller manager
        self.controller_time = 0.0
        self._cm_pending = False
        self.follow = False                    # live follow mode (state "following" once armed in it)
        self.follow_target = None              # newest (q, finger, received) from the twin
        self.follow_seen = None                # newest target already processed
        self.follow_raw = None                 # last target accepted (before stepping)
        self.motion: Motion | None = None      # what the robot is currently commanded to do
        self.follow_blocked = ""
        self.follow_sent = 0
        self.finger_cmd = None                 # last gripper command while following
        self.finger_seen, self.finger_changed = None, 0.0

        self.arm_client = self.gripper_client = self.traj_pub = None
        if not self.dry_run:
            from control_msgs.action import FollowJointTrajectory, GripperCommand
            from rclpy.action import ActionClient

            self._fjt, self._gc = FollowJointTrajectory, GripperCommand
            self.arm_client = ActionClient(self, FollowJointTrajectory, self.arm_action)
            self.gripper_client = ActionClient(self, GripperCommand, self.gripper_action)
            self.traj_pub = self.create_publisher(JointTrajectory, self.follow_topic, 10)
            # The action server and topic exist as soon as the controller is loaded, even when it
            # failed to activate (e.g. robot "User stopped"): ask the controller manager instead.
            from controller_manager_msgs.srv import ListControllers

            self._list_controllers = ListControllers
            self.cm_client = self.create_client(ListControllers, f"{self.controller_manager}/list_controllers")
            self.create_timer(1.0, self._poll_controller)

        for topic in topics:
            self.create_subscription(JointState, topic, self._on_joints, 10)
        self.create_subscription(JointState, "~/goal", self._on_goal, 1)
        self.plan_pub = self.create_publisher(JointTrajectory, "~/plan", LATCHED)
        self.status_pub = self.create_publisher(String, "~/status", LATCHED)
        self.create_service(SetBool, "~/arm", self._on_arm)
        self.create_service(Trigger, "~/execute", self._on_execute)
        self.create_service(Trigger, "~/stop", self._on_stop)
        self.create_subscription(JointState, "~/follow_goal", self._on_follow_goal, 1)
        self.create_service(SetBool, "~/follow", self._on_follow)
        self.create_timer(1.0 / self.follow_rate, self._follow_step)
        self.create_timer(0.02, self._monitor)
        self.create_timer(0.5, self._publish_status)
        self.get_logger().info(f"{self.message}. Joint states from {topics}.")
        self._publish_status()

    # ------------------------------------------------------------------ inputs
    def _on_joints(self, msg: JointState) -> None:
        pos = dict(zip(msg.name, msg.position))
        now = time.monotonic()
        if all(j in pos for j in ARM_JOINTS):
            self.q = np.array([pos[j] for j in ARM_JOINTS])
            self.q_time = now
        if FINGER_JOINT in pos:
            self.finger = float(pos[FINGER_JOINT])
            self.finger_time = now

    def _state_age(self) -> float:
        return time.monotonic() - self.q_time if self.q is not None else float("inf")

    def _on_goal(self, msg: JointState) -> None:
        goal_id = msg.header.frame_id or f"goal-{int(time.time() * 1000)}"
        if self.follow:
            return self._reject(goal_id, "live follow is on: turn it off to plan")
        if self.state == "executing":
            return self._set_message(f"goal {goal_id} ignored: a motion is executing")
        if self._state_age() > self.state_timeout:
            return self._reject(goal_id, "no fresh robot joint states (is franka_ros2 running?)")
        pos = dict(zip(msg.name, msg.position))
        if not all(j in pos for j in ARM_JOINTS):
            return self._reject(goal_id, "goal must contain fr3_joint1..7")
        finger_goal = pos.get(FINGER_JOINT)
        finger_now = self.finger if self.finger is not None else 0.04
        if finger_goal is not None and self.finger is not None and abs(finger_goal - self.finger) < 1e-3:
            finger_goal = None  # gripper already there
        plan = plan_motion(self.model, self.q.copy(), np.array([pos[j] for j in ARM_JOINTS]), self.limits,
                           self.pairs, finger=finger_now, finger_goal=finger_goal)
        self.last_activity = time.monotonic()
        if plan.ok and finger_goal is None and float(np.max(np.abs(plan.q_goal - plan.q_start))) < 1e-3:
            plan.ok, plan.reason = False, "the robot is already at this goal"
        if not plan.ok:
            return self._reject(goal_id, plan.reason)
        self.plan, self.plan_id, self.plan_time = plan, goal_id, time.monotonic()
        self.last_plan = {"id": goal_id, **plan.summary()}
        traj = JointTrajectory()
        traj.header.stamp = self.get_clock().now().to_msg()
        traj.header.frame_id = goal_id
        traj.joint_names = list(ARM_JOINTS)
        for t, q, v, a in zip(plan.times, plan.positions, plan.velocities, plan.accelerations):
            traj.points.append(JointTrajectoryPoint(positions=q.tolist(), velocities=v.tolist(),
                                                    accelerations=a.tolist(), time_from_start=_duration(t)))
        self.plan_pub.publish(traj)
        self._set_message(f"plan {goal_id} ok: {plan.duration:.1f} s, TCP up to {plan.max_tcp_speed:.3f} m/s"
                          + ("" if finger_goal is None else f", then gripper to {2 * finger_goal * 1000:.0f} mm"))

    def _reject(self, goal_id: str, reason: str) -> None:
        self.plan_id, self.plan = goal_id, None
        self.last_plan = {"id": goal_id, "ok": False, "reason": reason}
        self._set_message(f"plan {goal_id} rejected: {reason}", warn=True)

    # ------------------------------------------------------------------ services
    def _on_arm(self, req: SetBool.Request, res: SetBool.Response) -> SetBool.Response:
        if req.data and self.follow:
            res.success, res.message = self._arm_follow()
            self._set_message(res.message, warn=not res.success)
            return res
        if req.data:
            if self.state == "executing":
                res.success, res.message = False, "already executing"
            elif not self._controller_active():
                res.success, res.message = False, self._controller_problem()
            else:
                self.state, self.armed_since, self.last_activity = "armed", time.monotonic(), time.monotonic()
                res.success, res.message = True, "armed" + (" (DRY RUN: nothing will move)" if self.dry_run else "")
        else:
            self._cancel("disarmed")
            res.success, res.message = True, "disarmed"
        self._set_message(res.message)
        return res

    def _on_execute(self, req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        ok, why = self._can_execute()
        if not ok:
            res.success, res.message = False, why
            self._set_message(f"execute refused: {why}", warn=True)
            return res
        plan = self.plan
        self.last_activity = time.monotonic()
        arm_moves = float(np.max(np.abs(plan.q_goal - plan.q_start))) > 1e-3
        if self.dry_run:
            res.success = True
            res.message = (f"DRY RUN: would send {len(plan.times)} points / {plan.duration:.1f} s to {self.arm_action}"
                           if arm_moves else "DRY RUN: no arm motion needed")
            if plan.finger_goal is not None:
                res.message += f"; gripper to {2 * plan.finger_goal * 1000:.0f} mm via {self.gripper_action}"
            self.plan = None  # a plan is used once
            self._set_message(res.message)
            return res
        if arm_moves and not self.arm_client.server_is_ready():
            res.success, res.message = False, f"{self.arm_action} not available (franka_ros2 controller running?)"
            self._set_message(res.message, warn=True)
            return res
        if plan.finger_goal is not None and not self.gripper_client.server_is_ready():
            res.success, res.message = False, f"{self.gripper_action} not available"
            self._set_message(res.message, warn=True)
            return res
        self.state = "executing"
        self.plan = None
        self._active = plan
        if arm_moves:
            self._send_arm(plan)
            res.message = f"executing {plan.duration:.1f} s motion"
        else:
            self._send_gripper(plan.finger_goal)
            res.message = "moving the gripper"
        res.success = True
        self._set_message(res.message)
        return res

    def _controller_active(self) -> bool:
        return self.dry_run or (self.controller_state == "active" and time.monotonic() - self.controller_time < 3.0)

    def _controller_problem(self) -> str:
        if self.controller_state is None or time.monotonic() - self.controller_time > 3.0:
            return f"no answer from {self.controller_manager} (is franka_ros2 running?)"
        return (f"{self.controller_name} is {self.controller_state}, not active. Release the robot's stop button "
                "(robot in execution mode) and restart franka_ros2")

    def _poll_controller(self) -> None:
        if self._cm_pending or not self.cm_client.service_is_ready():
            return
        self._cm_pending = True
        self.cm_client.call_async(self._list_controllers.Request()).add_done_callback(self._on_controllers)

    def _on_controllers(self, future) -> None:
        self._cm_pending = False
        result = future.result()
        if result is None:
            return
        states = {c.name: c.state for c in result.controller}
        state = states.get(self.controller_name, "not loaded")
        if state != self.controller_state and self.controller_state is not None:
            self._set_message(f"{self.controller_name}: {self.controller_state} -> {state}", warn=state != "active")
        self.controller_state, self.controller_time = state, time.monotonic()
        if state != "active" and self.state in ("executing", "following"):
            self._fault(f"{self.controller_name} became {state}")

    def _can_execute(self) -> tuple[bool, str]:
        if self.follow:
            return False, "live follow is on: turn it off to execute plans"
        if self.state == "executing":
            return False, "already executing"
        if self.state != "armed":
            return False, "not armed"
        if self.plan is None or not self.plan.ok:
            return False, "no valid plan: plan a goal first"
        if time.monotonic() - self.plan_time > self.plan_timeout:
            return False, f"plan older than {self.plan_timeout:.0f} s: plan again"
        if self._state_age() > self.state_timeout:
            return False, "no fresh robot joint states"
        if not self._controller_active():
            return False, self._controller_problem()
        err = float(np.max(np.abs(self.q - self.plan.q_start)))
        if err > self.start_tolerance:
            return False, f"robot moved {err:.3f} rad since planning: plan again"
        return True, ""

    def _on_stop(self, req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        was = self.state
        self._cancel("stop requested")
        res.success, res.message = True, f"stopped ({was} -> disarmed)"
        return res

    # ------------------------------------------------------------------ execution
    def _send_arm(self, plan: Plan) -> None:
        goal = self._fjt.Goal()
        goal.trajectory.joint_names = list(ARM_JOINTS)
        for t, q, v, a in zip(plan.times, plan.positions, plan.velocities, plan.accelerations):
            goal.trajectory.points.append(JointTrajectoryPoint(
                positions=q.tolist(), velocities=v.tolist(), accelerations=a.tolist(), time_from_start=_duration(t)))
        goal.goal_time_tolerance = _duration(0.5)
        self.exec_start = None
        future = self.arm_client.send_goal_async(goal)
        future.add_done_callback(lambda f: self._on_arm_accepted(f, plan))

    def _on_arm_accepted(self, future, plan: Plan) -> None:
        handle = future.result()
        if self.state != "executing":  # stopped meanwhile
            if handle.accepted:
                handle.cancel_goal_async()
            return
        if not handle.accepted:
            return self._fault("arm controller rejected the trajectory")
        self.arm_goal, self.exec_start = handle, time.monotonic()
        handle.get_result_async().add_done_callback(lambda f: self._on_arm_result(f, plan))

    def _on_arm_result(self, future, plan: Plan) -> None:
        self.arm_goal = None
        if self.state != "executing":
            return
        result = future.result()
        code = result.result.error_code
        if result.status != 4 or code != 0:  # 4 = STATUS_SUCCEEDED
            return self._fault(f"arm motion ended with status {result.status}, error {code} {result.result.error_string}")
        if plan.finger_goal is not None:
            self._send_gripper(plan.finger_goal)
        else:
            self._done("motion finished")

    def _send_gripper(self, finger: float) -> None:
        goal = self._gc.Goal()
        goal.command.position = float(finger)  # franka_gripper: per-finger position (width / 2)
        goal.command.max_effort = float(self.gripper_max_effort)
        future = self.gripper_client.send_goal_async(goal)
        future.add_done_callback(self._on_gripper_accepted)

    def _on_gripper_accepted(self, future) -> None:
        handle = future.result()
        if self.state not in ("executing", "following"):  # stopped meanwhile
            if handle.accepted:
                handle.cancel_goal_async()
            return
        if not handle.accepted:
            self.gripper_goal = None
            return self._fault("gripper rejected the command")
        self.gripper_goal = handle
        handle.get_result_async().add_done_callback(self._on_gripper_result)

    def _on_gripper_result(self, future) -> None:
        self.gripper_goal = None
        r = future.result().result
        if self.state == "following":
            return self._set_message(f"gripper at {2 * r.position * 1000:.0f} mm" + (" (holding an object)" if r.stalled else ""))
        if self.state != "executing":
            return
        self._done(f"gripper at {2 * r.position * 1000:.0f} mm" + (" (holding an object)" if r.stalled else ""))

    def _monitor(self) -> None:
        now = time.monotonic()
        if self.state in ("armed", "following") and now - self.last_activity > self.arm_timeout:
            self._cancel(f"disarmed after {self.arm_timeout:.0f} s without activity")
        if self.state == "following":
            return self._monitor_follow(now)
        if self.state != "executing":
            return
        if self._state_age() > self.state_timeout:
            return self._fault("robot joint states stopped arriving during motion")
        plan = getattr(self, "_active", None)
        if self.arm_goal is None or self.exec_start is None or plan is None:
            return
        t = now - self.exec_start
        # Allow up to 0.3 s of lag between the plan clock here and the controller.
        err = min(float(np.max(np.abs(self.q - plan_at(plan, t - lag)))) for lag in np.arange(0.0, 0.31, 0.02))
        if err > self.tracking_tolerance:
            return self._fault(f"robot deviates {err:.3f} rad from the plan")
        if t > plan.duration + 5.0:
            return self._fault("motion did not finish in time")

    def _cancel(self, why: str) -> None:
        if self.state == "following":
            self._brake()
        for handle in (self.arm_goal, self.gripper_goal):
            if handle is not None and handle is not True:
                handle.cancel_goal_async()
        self.arm_goal = self.gripper_goal = None
        self.state = "disarmed"
        self._set_message(why, warn=why not in ("disarmed",))

    def _fault(self, why: str) -> None:
        self._cancel(f"FAULT: {why}; motion cancelled")

    def _done(self, why: str) -> None:
        self.state = "armed"
        self.last_activity = time.monotonic()
        self._set_message(why)

    # ------------------------------------------------------------------ live follow
    def _on_follow(self, req: SetBool.Request, res: SetBool.Response) -> SetBool.Response:
        if req.data and self.state == "executing":
            res.success, res.message = False, "a motion is executing: wait or stop it first"
        else:
            self._cancel("disarmed")  # entering or leaving follow always disarms (and brakes)
            self.follow, self.follow_blocked = bool(req.data), ""
            self.plan = None
            res.success = True
            res.message = "live follow on: arm to start following" if req.data else "live follow off"
        self._set_message(res.message, warn=not res.success)
        return res

    def _on_follow_goal(self, msg: JointState) -> None:
        pos = dict(zip(msg.name, msg.position))
        if all(j in pos for j in ARM_JOINTS) and all(np.isfinite(pos[j]) for j in ARM_JOINTS):
            finger = pos.get(FINGER_JOINT)
            self.follow_target = (np.array([pos[j] for j in ARM_JOINTS]), finger, time.monotonic())

    def _arm_follow(self) -> tuple[bool, str]:
        if self.state == "executing":
            return False, "a motion is executing"
        if self._state_age() > self.state_timeout:
            return False, "no fresh robot joint states (is franka_ros2 running?)"
        if self.follow_target is None or time.monotonic() - self.follow_target[2] > self.follow_timeout:
            return False, "no live target from the twin"
        q_goal, finger, _ = self.follow_target
        err = float(np.max(np.abs(q_goal - self.q)))
        if err > self.follow_arm_tolerance:
            return False, f"the target is {err:.3f} rad away from the robot: set Target = robot, then arm"
        if finger is not None and self.finger is not None and abs(finger - self.finger) > self.follow_gripper_deadband:
            return False, "the gripper target differs from the gripper: set Target = robot, then arm"
        if not self._controller_active():
            return False, self._controller_problem()
        now = time.monotonic()
        self.state, self.armed_since, self.last_activity = "following", now, now
        self.motion = rest(self.q.copy(), now)
        self.follow_raw, self.follow_seen, self.follow_blocked = q_goal.copy(), None, ""
        self.finger_cmd = self.finger
        return True, "following the twin" + (" (DRY RUN: nothing will move)" if self.dry_run else "")

    def _follow_step(self) -> None:
        if self.state != "following" or self.follow_target is None:
            return
        q_goal, finger_goal, _ = self.follow_target
        # Start the new motion slightly in the future, from where the current one will be then:
        # the controller blends into it smoothly and the computation below has time to finish.
        lead_time = 0.05
        t0 = time.monotonic() + lead_time
        stamp = self.get_clock().now() + RosDuration(seconds=lead_time)
        changed = self.follow_seen is None or np.max(np.abs(q_goal - self.follow_seen)) > 1e-5
        # A far target is approached in steps of follow_max_lead: keep stepping while it is not
        # reached. A blocked target is retried only once it changes.
        stepping = not self.follow_blocked and self.motion is not None and np.max(np.abs(self.motion.goal - q_goal)) > 1e-5
        if changed or stepping:
            self.follow_seen = q_goal.copy()
            self._follow_arm(q_goal, t0, stamp)
        self._follow_gripper(finger_goal)

    def _follow_arm(self, q_goal: np.ndarray, t0: float, stamp) -> None:
        q_cmd, v_cmd = self.motion.at(t0)
        jump = min(float(np.max(np.abs(q_goal - self.follow_raw))), float(np.max(np.abs(q_goal - q_cmd))))
        if jump > self.follow_max_jump:
            return self._set_blocked(f"target jumped {jump:.2f} rad: bring it back near the robot or set Target = robot")
        delta = q_goal - q_cmd
        lead = float(np.max(np.abs(delta)))
        target = q_cmd + delta * min(1.0, self.follow_max_lead / lead) if lead > 1e-9 else q_goal
        motion = predict(self.model, q_cmd, v_cmd, target, self.limits, t0)
        finger = self.finger if self.finger is not None else 0.04
        problem = check_motion(self.model, motion, finger, self.limits, self.pairs, self.follow_check_step)
        if problem:
            return self._set_blocked(problem)
        self.motion, self.follow_raw = motion, q_goal.copy()
        self.last_activity = time.monotonic()
        self._set_blocked("")
        self._send_motion(motion, stamp)

    def _set_blocked(self, why: str) -> None:
        if why != self.follow_blocked:
            self.follow_blocked = why
            self._set_message(f"target not followed: {why}" if why else "following the twin", warn=bool(why))

    def _send_motion(self, motion: Motion, stamp) -> None:
        if len(motion.q) < 2:  # already there: nothing to send (the controller rejects empty trajectories)
            return
        self.follow_sent += 1
        if self.dry_run:
            return
        traj = JointTrajectory()
        traj.header.stamp = stamp.to_msg()
        traj.joint_names = list(ARM_JOINTS)
        for k in range(1, len(motion.q)):
            traj.points.append(JointTrajectoryPoint(positions=motion.q[k].tolist(), velocities=motion.v[k].tolist(),
                                                    time_from_start=_duration(k * motion.dt)))
        self.traj_pub.publish(traj)

    def _brake(self) -> None:
        """Replace the streamed motion with the quickest smooth stop."""
        if self.motion is None:
            return
        t0 = time.monotonic() + 0.02
        q, v = self.motion.at(t0)
        self.motion = braking(q, v, t0, self.follow_brake_acc)
        self._send_motion(self.motion, self.get_clock().now() + RosDuration(seconds=0.02))
        self.motion = None

    def _follow_gripper(self, finger_goal) -> None:
        if finger_goal is None:
            return
        now = time.monotonic()
        if self.finger_seen is None or abs(finger_goal - self.finger_seen) > 1e-4:
            self.finger_seen, self.finger_changed = finger_goal, now
            return
        # Move the gripper once its target has settled (the gripper runs one command at a time).
        if (now - self.finger_changed < 0.3 or self.gripper_goal is not None
                or abs(finger_goal - (self.finger_cmd if self.finger_cmd is not None else -1)) <= self.follow_gripper_deadband):
            return
        self.finger_cmd = finger_goal
        if self.dry_run:
            return self._set_message(f"DRY RUN: would move the gripper to {2 * finger_goal * 1000:.0f} mm")
        if not self.gripper_client.server_is_ready():
            return self._set_message(f"{self.gripper_action} not available: gripper not moved", warn=True)
        self.gripper_goal = True  # placeholder until accepted: one command at a time
        self._send_gripper(finger_goal)
        self._set_message(f"gripper to {2 * finger_goal * 1000:.0f} mm")

    def _monitor_follow(self, now: float) -> None:
        if self._state_age() > self.state_timeout:
            return self._fault("robot joint states stopped arriving while following")
        if self.follow_target is None or now - self.follow_target[2] > self.follow_timeout:
            return self._cancel(f"no target from the twin for {self.follow_timeout:.1f} s: braked and disarmed")
        if self.motion is None or self.dry_run:  # in a dry run the robot is not meant to move
            return
        err = min(float(np.max(np.abs(self.q - self.motion.at(now - lag)[0]))) for lag in np.arange(0.0, 0.31, 0.02))
        if err > self.tracking_tolerance:
            self._fault(f"robot deviates {err:.3f} rad from the commanded motion")

    # ------------------------------------------------------------------ status
    def _set_message(self, text: str, warn: bool = False) -> None:
        self.message = text
        # rclpy fixes the severity per call site, so warnings and infos need separate calls.
        if warn:
            self.get_logger().warning(text)
        else:
            self.get_logger().info(text)
        self._publish_status()

    def _publish_status(self) -> None:
        age = self._state_age()
        status = {
            "state": self.state,
            "dry_run": self.dry_run,
            "message": self.message,
            "robot_state_age": None if age == float("inf") else round(age, 3),
            "robot_q": None if self.q is None else [round(float(v), 4) for v in self.q],
            "finger": self.finger,
            "plan_id": self.plan_id,
            "last_plan": self.last_plan,
            "executable_plan": None if self.plan is None else {"id": self.plan_id, "age": round(time.monotonic() - self.plan_time, 1)},
            "controller_ready": None if self.arm_client is None else self._controller_active(),
            "controller_state": self.controller_state,
            "gripper_ready": None if self.gripper_client is None else self.gripper_client.server_is_ready(),
            "follow": self.follow,
            "follow_blocked": self.follow_blocked,
            "follow_sent": self.follow_sent,
            "limits": {"max_joint_speed": self.limits.max_joint_speed, "max_tcp_speed": self.limits.max_tcp_speed},
        }
        self.status_pub.publish(String(data=json.dumps(status)))


def main() -> None:
    # Handle Ctrl-C / SIGTERM ourselves so the context is still alive to brake and disarm on exit
    # (rclpy's own handler would shut it down first).
    def on_sigterm(*_):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, on_sigterm)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Commander()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._cancel("commander shutting down")
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

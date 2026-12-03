# Controlling the FR3 over ROS 2 (any simulator or client, no changes on rebelfranka)

This guide is for a ROS 2 program on another machine that **mirrors** the real Franka Research 3 or **commands** it. Examples: a different simulator, a Mac, or a script.

It describes the interfaces that already run on the robot computer **`rebelfranka`**. Nothing on rebelfranka has to be edited or rebuilt. The only exception is a one-time firewall rule for a new machine (§2.3).

The Isaac Sim twin in this repo is just one client of these interfaces. Nothing on the robot side is specific to Isaac.

Source of truth: `robot_side/fr3_twin_commander/` (deployed byte-identical in `rebelfranka:~/fr3_ws/src`, checked 2026-11-26)
and `rebelfranka:~/fr3_ws/src/fr3_state_publisher`.

---

## 1. Overview

```
                 rebelfranka (ROS 2 Jazzy, FastDDS, domain 0)
 ┌──────────────────────────────────────────────────────────────────────────┐
 │  FCI — ONE client at a time, so EITHER (A) OR (B) runs:                  │
 │                                                                          │
 │  (A) fr3_state_publisher (read-only)   ──► /tracking/joint_states        │
 │                                                                          │
 │  (B) franka_ros2 driver                ──► /franka/joint_states (1 kHz)  │
 │        fr3_arm_controller (JTC)            /franka_gripper/joint_states  │
 │        franka_gripper                      /joint_states (30 Hz, merged) │
 │            ▲                                                             │
 │            │ FollowJointTrajectory / joint_trajectory / GripperCommand   │
 │      fr3_twin_commander  ◄── /twin_commander/* (goal, follow_goal,       │
 │      (plans + safety checks)    arm, execute, stop, follow, plan, status)│
 └──────────────────────────────────────────────────────────────────────────┘
                     ▲ subscribe joint states    │ publish goals / call services
                     │                           ▼
              your simulator / client (Isaac twin, Mac, script, ...)
```

- **Mirroring only:** subscribe to the joint states. Mode (A) or (B) both work.
- **Commanding:** mode (B) must run, and you talk **only** to `/twin_commander/*`. The commander plans from the
  robot's **measured** joints and checks every motion. It is the only node that sends anything to the controller.

---

## 2. Network / DDS setup on your machine

### 2.1 Required settings

| Setting | Value | Notes |
|---|---|---|
| ROS distro | **Jazzy** (recommended) | Other distros often interoperate for these standard messages, but this is not guaranteed |
| `RMW_IMPLEMENTATION` | `rmw_fastrtps_cpp` | rebelfranka runs FastDDS only (no Cyclone installed there) |
| `ROS_DOMAIN_ID` | `0` (or unset) | rebelfranka uses the default domain |
| `ROS_AUTOMATIC_DISCOVERY_RANGE` | `SUBNET` | Jazzy default. On Humble the equivalent is `ROS_LOCALHOST_ONLY=0` |
| Network | same LAN subnet | Multicast discovery does **not** cross Tailscale (see 2.4) |

```bash
export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
```

Isaac Sim note: Isaac's bundled ROS 2 libraries are used instead of `/opt/ros`. See `twin/ros_env.py` and `README.md`.

### 2.2 Wi-Fi

Turn Wi-Fi power saving **off** on the client. With it on, pings spiked to 0.3–1.6 s, so live follow kept braking ("no target from the twin for 0.5 s"). If follow disarms by itself, `ping <robot-pc>` first. It should be a few ms.

### 2.3 Firewall on rebelfranka (once per new machine)

ufw is active on rebelfranka and only allows known hosts. DDS uses changing UDP ports (7400+), so allow the whole host:

```bash
# on rebelfranka
sudo ufw allow from <CLIENT_IP> comment '<name> - ros2'
sudo ufw status numbered
```

On a Mac, get `<CLIENT_IP>` with `ipconfig getifaddr en0`. Reserve the address in DHCP, or the rule stops working when it changes.

### 2.4 Mac specifics

- ROS 2 is easiest on macOS through **RoboStack** (conda/pixi `ros-jazzy-*` packages, including osx-arm64).
  Docker Desktop on macOS runs containers in a VM, which usually breaks DDS multicast discovery and advertises unreachable addresses, so avoid it for this.
- Tailscale instead of the LAN would need FastDDS initial peers or a discovery server. Use the LAN.

### 2.5 Connectivity check

```bash
ros2 topic list                                  # should list /twin_commander/*, /franka/* or /tracking/*
ros2 topic hz /tracking/joint_states             # mode (A): ~100 Hz
ros2 topic hz /joint_states                      # mode (B): ~30 Hz
ros2 topic echo /twin_commander/status --qos-durability transient_local --qos-reliability reliable
```

If `topic list` is empty: check the firewall rule, domain, RMW and Wi-Fi. Also run `ros2 daemon stop` and retry, because a stale daemon can hide topics.

---

## 3. Starting things on rebelfranka (existing launch files, no edits)

FCI accepts **one client at a time**. Before starting anything, make sure nobody else is using the robot: Desk, the Telekinesis web app on :8080, scripts.
The robot must be unlocked and in execution mode, **not "User stopped"**. Otherwise `fr3_arm_controller` fails to activate, and the commander refuses to arm.

```bash
ssh rebelfranka@<robot-pc>
# the login shell is zsh: wrap sourcing in bash, e.g.  bash -c 'source ... && ros2 launch ...'
```

**(A) Mirror only (read-only, cannot move the robot):**
```bash
source ~/fr3_ws/install/setup.bash
ros2 launch fr3_state_publisher fr3_state.launch.py robot_ip:=<fci-ip>
#   publish_rate:=100.0 (default, up to 1000)   launch_bridge:=false (if fr3_foxglove already runs on :8765)
#   use_fake_hardware:=true                     no robot: publishes a sine sweep instead
```

**(B) Driver + commander (needed to command):**
```bash
source ~/workspace/franka_ros2_ws/install/setup.bash && source ~/fr3_ws/install/setup.bash
ros2 launch franka_fr3_moveit_config moveit.launch.py robot_ip:=<fci-ip> use_rviz:=false   # terminal 1
ros2 launch fr3_twin_commander commander.launch.py                  # terminal 2: DRY RUN (default)
ros2 launch fr3_twin_commander commander.launch.py dry_run:=false   # real motion, once the dry run looks right
```

In a **dry run**, the commander does everything: it plans, checks, arms, follows and reports. It never creates the action clients or the trajectory publisher, so nothing can move. Test your client against the dry run first. `status.dry_run` tells you which mode is running.

To stop a node, use Ctrl-C (or SIGTERM). Stopping the commander while following publishes a braking trajectory first.
Gotcha: `timeout … ros2 run` leaves the C++ node orphaned. Kill it by PID.

---

## 4. Joint conventions (all interfaces)

| Joint | Unit | Notes |
|---|---|---|
| `fr3_joint1` … `fr3_joint7` | rad | franka_description 2.9.0 (`robot_type:=fr3`) |
| `fr3_finger_joint1`, `fr3_finger_joint2` | m, **per finger** | gripper width = 2 × finger. Open = 0.04 (80 mm) |

- Messages are `sensor_msgs/JointState`. Fields are matched **by name**, so order doesn't matter and extra joints are ignored.
- Kinematics: use franka_description 2.9.0 (`assets/fr3/fr3.urdf` in this repo) so that what your simulator *shows* matches what the
  robot does. Commands are in joint space, so a different model cannot cause a wrong *command*. It only makes the displayed TCP differ from the real one.
- Robot base frame (`fr3_link0`) in the lab: the table top is at z = 0. Front edge at x = 0.38 m, sides at y = ±0.37 m.
- "Ready" pose: `[0, -π/4, 0, -3π/4, 0, π/2, π/4]`.

---

## 5. Reading the robot (mirror)

| Topic | Mode | Rate | Content |
|---|---|---|---|
| `/tracking/joint_states` | A | 100 Hz (`publish_rate`) | 7 arm joints (position, velocity, measured torque as effort) + 2 fingers (width/2) |
| `/franka/joint_states` | B | 1 kHz | arm joints |
| `/franka_gripper/joint_states` | B | lower | finger joints |
| `/joint_states` | B | ~30 Hz | arm + gripper merged |
| `/twin_relay/franka/joint_states`, `/twin_relay/franka_gripper/joint_states`, `/twin_relay/franka_robot_state_broadcaster/*`, `/twin_relay/fr3_haptic_controller/status` | B | ≤ 100 Hz | the same, republished by `twin_relay` for machines on the network |

Tips:
- **From another machine, subscribe to `/twin_relay/...`, never to the driver's topics.** Over Wi-Fi, a stall blocks
  the sending thread (measured: up to 1.6 s), and every local subscriber of that topic starves with it. On
  `/franka/joint_states` that is the commander, which then stops the motion ("robot joint states stopped arriving").
- Subscribe with **depth 1** (keep newest) and drive your simulator from the latest message. Robot states arrive faster than a simulator ticks.
- Python decoding the 1 kHz `/franka/joint_states` costs about half a CPU core. Prefer `/joint_states` (30 Hz) for display.
- To support both modes, subscribe to all of them and take whichever is live. The Isaac twin does this (`config/twin.yaml → ros2.mirror.topics`).
- `effort` is the **measured** joint torque. Don't feed it to a gravity-free simulator as a command.
- In mode A, `/tf` from `robot_state_publisher` has no joint data (its input was remapped). Compute FK yourself.

---

## 6. Commanding the robot: `/twin_commander/*`

### 6.1 Interfaces

| Name | Type | Dir | QoS | Meaning |
|---|---|---|---|---|
| `/twin_commander/goal` | `sensor_msgs/JointState` | in | reliable, depth 1 | plan request: `fr3_joint1..7` (+ optional `fr3_finger_joint1`). **`header.frame_id` = your goal id** |
| `/twin_commander/plan` | `trajectory_msgs/JointTrajectory` | out | reliable, **transient local** | accepted plan (preview), `header.frame_id` = goal id |
| `/twin_commander/status` | `std_msgs/String` (JSON) | out | reliable, **transient local** | 2 Hz and on every change (§6.2) |
| `/twin_commander/arm` | `std_srvs/SetBool` | srv | | `true` arm, `false` disarm (brakes if following) |
| `/twin_commander/execute` | `std_srvs/Trigger` | srv | | run the latest plan |
| `/twin_commander/stop` | `std_srvs/Trigger` | srv | | cancel / brake, then disarm. Always allowed |
| `/twin_commander/follow` | `std_srvs/SetBool` | srv | | live-follow mode on / off (always disarms first) |
| `/twin_commander/follow_goal` | `sensor_msgs/JointState` | in | reliable, depth 1 | live target, same fields as `goal`, **streamed continuously** |

QoS rules:
- Your publishers on `goal` and `follow_goal` must be **RELIABLE**, the rclpy/rclcpp default. A best-effort publisher does not match the commander's reliable subscriber, and nothing arrives.
- Subscribe to `plan` and `status` with `RELIABLE + TRANSIENT_LOCAL + depth 1`. You then get the latest values even if you subscribe later.
  `plan` is published **once** per goal, so a volatile subscriber that starts late misses it.
- Before publishing a one-off `goal`, wait until `publisher.get_subscription_count() > 0`. A message sent before discovery finishes is lost.

### 6.2 Status JSON

```jsonc
{
  "state": "disarmed",          // disarmed | armed | executing | following
  "dry_run": true,              // true: nothing will ever move
  "message": "plan g1 ok: 3.2 s, TCP up to 0.087 m/s",   // last event / error, human readable
  "robot_state_age": 0.002,     // s since the last /franka/joint_states (null = never)
  "robot_q": [0.0, -0.785, ...],// measured arm joints (rad, 4 decimals)
  "finger": 0.04,               // measured per-finger opening (m)
  "plan_id": "g1",
  "last_plan": {"id": "g1", "ok": true, "reason": "", "duration": 3.2, "max_joint_delta": 0.5,
                "max_tcp_speed": 0.087, "points": 65, "finger_goal": null},
                // on rejection: {"id": "g1", "ok": false, "reason": "..."}
  "executable_plan": {"id": "g1", "age": 4.1},   // null if none (plans are used once)
  "controller_ready": true,     // null in dry run; fr3_arm_controller "active"
  "controller_state": "active", // from /controller_manager/list_controllers
  "gripper_ready": true,        // null in dry run
  "follow": false,              // follow mode on
  "follow_blocked": "",         // non-empty: why the current live target is NOT being followed
  "follow_sent": 0,             // number of trajectories streamed (counts in dry run too)
  "limits": {"max_joint_speed": 0.5, "max_tcp_speed": 0.1}
}
```

The commander is *connected* if a status arrived within the last ~2 s.

### 6.3 What every motion is checked against

| Check | Value |
|---|---|
| Joint limits | URDF limits minus 0.05 rad |
| Table | every moving link's collision mesh + fingers ≥ 1 cm above z = 0, along the **whole path** (every 20 ms / 0.04 rad) |
| Self-collision | Franka's capsule model (franka_description `with_sc`, SRDF pairs) |
| TCP workspace box (base frame) | x ∈ [-0.80, 0.85], y ∈ [-0.80, 0.80], z ∈ [0.0, 1.20] m |
| Speed / accel | ≤ 0.5 rad/s per joint, ≤ 1 rad/s², TCP ≤ 0.1 m/s. Plans last 1–30 s |
| Robot state | joint states younger than 0.5 s |
| Controller | `fr3_arm_controller` reported **active** by the controller manager |

**Not checked:** obstacles other than the table (objects, camera tripods, cables) and contact forces.
These are software checks, not safety functions. Keep the robot's stop device in hand and someone watching the robot.

Limits are in `rebelfranka:~/fr3_ws/src/fr3_twin_commander/config/commander.yaml`. Changing them counts as a change on rebelfranka and needs a rebuild.

### 6.4 Mode 1: move, then confirm

```
publish goal (frame_id = id) ──► status.last_plan.id == id ?
                                   ├─ ok: false → status.last_plan.reason, stop here
                                   └─ ok: true  → (optional) preview /twin_commander/plan
call arm(true)      → success  (state: armed)
call execute()      → success  (state: executing)
wait until state != executing
   state == armed    → finished ("motion finished" / "gripper at N mm")
   state == disarmed → fault, see message ("FAULT: ...")
call stop() at any time to cancel
```

Rules:
- Use a **unique** goal id every time (e.g. `mysim-<ms timestamp>`). Without one, the commander makes one up, and you can't match the answer.
- A goal is **planned from the measured robot pose at that moment**. Execute is refused if the robot has since moved > 0.01 rad
  ("plan again"), the plan is older than **120 s**, or another goal replaced it. Each plan can be executed **once**.
- Goals are refused while follow mode is on, and ignored while executing.
- A finger goal within 1 mm of the current opening is dropped. A goal equal to the current pose is rejected ("already at this goal").
- Gripper: the arm moves first, then the gripper (`GripperCommand`, position = per-finger m, 20 N when grasping).
- During execution, the motion is cancelled (FAULT, disarm) if the robot deviates > 0.1 rad from the plan, if joint states stop, if the controller
  leaves `active`, or if the motion runs 5 s over time.
- Armed with no activity for **300 s** → disarms itself.
- Dry run: `execute` answers `"DRY RUN: would send N points / T s ..."`. The state stays `armed`.

### 6.5 Mode 2: live follow (stream a target, the robot follows)

```
call follow(true)                    (disarms; state: disarmed, follow: true)
start streaming follow_goal at ~30 Hz, target = CURRENT measured pose (+ current finger)
call arm(true)                       → refused unless target within 0.02 rad (finger within 2 mm) of the robot
                                       (state: following)
move the target; keep streaming      → robot follows within the limits
watch status.follow_blocked          → non-empty: target not followed (robot stopped at the last good pose)
call arm(false) / stop() / follow(false)  → brake (2 rad/s²) and disarm
```

How it behaves:
- At 10 Hz, the commander turns the **newest** target into a smooth, acceleration-limited motion. The motion starts from the robot's current *commanded* position and velocity, so it doesn't jerk when the target changes. The commander checks the whole motion (§6.3) and streams it to
  `/fr3_arm_controller/joint_trajectory`. Every streamed motion **ends at rest** at a checked pose. If anything dies, the robot finishes that motion and stops.
- **Keep streaming even when the target is still.** If no `follow_goal` arrives for **0.5 s**, the commander brakes and disarms.
  ~30 Hz gives plenty of margin. Messages with NaN/inf arm values are dropped, which counts as no target.
- Target **> 0.6 rad** ahead of the commanded pose → approached in steps.
- Target that **jumps > 1 rad** (IK flip, slider click) → refused (`follow_blocked`). Bring it back near the robot.
- Target that fails a check (table, limits, self-collision, workspace) → not followed. The robot stops at the last good pose,
  `follow_blocked` gives the reason, and it is retried once the target changes.
- Speed caps are the same as for plans, so a fast target leaves the robot behind. It catches up.
- Gripper: include `fr3_finger_joint1` to control it, or leave it out to leave the gripper alone. It moves once the finger target has been
  still for **0.3 s** and differs by more than 2 mm. One command runs at a time.
- Also brakes + disarms if: joint states go stale, the robot deviates > 0.1 rad from the commanded motion, the controller leaves `active`,
  or there is no new motion for 300 s.
- Dry run: everything is computed and `follow_sent` counts up, but nothing is published.

### 6.6 Only one controlling client at a time

The commander has **no client ownership or authentication**. Any node on domain 0 can call its services, and the newest `follow_goal` from **any** publisher wins.
If two clients (e.g. the Isaac twin and your simulator) stream `follow_goal` at the same time, the target jumps between them. Close the other twin's live follow first.

### 6.7 Never do this from a client

- **Don't publish** `/joint_states`, `/franka/joint_states`, `/franka_gripper/joint_states`, `/tracking/joint_states` or `/tf`.
  The commander trusts `/franka/*` as the robot's **measured** state, so fake states there would make it plan from the wrong pose.
  Publish your simulator's own state under your own namespace (the Isaac twin uses `/isaac/*`).
- **Don't publish `/clock`** on domain 0, which the whole lab shares.
- **Don't send to `/fr3_arm_controller/*` or `/franka_gripper/*` directly.** It's technically possible without changing rebelfranka, but it skips every check above.
  Go through `/twin_commander/*`.
- Don't run `mock_robot` on domain 0. It refuses to, unless forced.

---

## 7. CLI examples (ros2 CLI on your machine)

```bash
ARM='[fr3_joint1, fr3_joint2, fr3_joint3, fr3_joint4, fr3_joint5, fr3_joint6, fr3_joint7]'

# status
ros2 topic echo /twin_commander/status --qos-durability transient_local --qos-reliability reliable

# move, then confirm: plan the ready pose with the gripper at 60 mm
ros2 topic pub -w 1 --once /twin_commander/goal sensor_msgs/msg/JointState \
  "{header: {frame_id: 'cli-1'}, name: [fr3_joint1, fr3_joint2, fr3_joint3, fr3_joint4, fr3_joint5, fr3_joint6, fr3_joint7, fr3_finger_joint1],
    position: [0.0, -0.785398, 0.0, -2.356194, 0.0, 1.570796, 0.785398, 0.03]}"
ros2 service call /twin_commander/arm std_srvs/srv/SetBool "{data: true}"
ros2 service call /twin_commander/execute std_srvs/srv/Trigger
ros2 service call /twin_commander/stop std_srvs/srv/Trigger      # any time

# live follow (target must equal the current robot pose when arming)
ros2 service call /twin_commander/follow std_srvs/srv/SetBool "{data: true}"
ros2 topic pub -r 30 /twin_commander/follow_goal sensor_msgs/msg/JointState "{name: $ARM, position: [<current q1..q7>]}" &
ros2 service call /twin_commander/arm std_srvs/srv/SetBool "{data: true}"
ros2 service call /twin_commander/follow std_srvs/srv/SetBool "{data: false}"
```

---

## 8. Reference Python client (rclpy)

This runs as-is with any Jazzy rclpy. It shows both modes. Against a dry-run commander, nothing moves.

```python
#!/usr/bin/env python3
"""Minimal fr3_twin_commander client: move-then-confirm and live follow."""
import json
import math
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

ARM = [f"fr3_joint{i}" for i in range(1, 8)]
FINGER = "fr3_finger_joint1"
NS = "/twin_commander"
LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class Client(Node):
    def __init__(self):
        super().__init__("my_sim_commander_client")
        self.q = self.finger = self.status = None
        # Mode B sources (the commander needs franka_ros2). /joint_states (30 Hz) would also do.
        for topic in ("/franka/joint_states", "/franka_gripper/joint_states"):
            self.create_subscription(JointState, topic, self._on_joints, 1)
        self.create_subscription(String, f"{NS}/status", self._on_status, LATCHED)
        self.goal_pub = self.create_publisher(JointState, f"{NS}/goal", 1)          # reliable (default)
        self.follow_pub = self.create_publisher(JointState, f"{NS}/follow_goal", 1)
        self.srv = {name: self.create_client(kind, f"{NS}/{name}")
                    for name, kind in (("arm", SetBool), ("follow", SetBool), ("execute", Trigger), ("stop", Trigger))}

    def _on_joints(self, msg):
        pos = dict(zip(msg.name, msg.position))
        if all(j in pos for j in ARM):
            self.q = [pos[j] for j in ARM]
        if FINGER in pos:
            self.finger = pos[FINGER]

    def _on_status(self, msg):
        self.status = json.loads(msg.data)

    def call(self, name, data=None):
        client = self.srv[name]
        if not client.wait_for_service(timeout_sec=3.0):
            raise RuntimeError(f"{NS}/{name} not available")
        request = client.srv_type.Request()
        if data is not None:
            request.data = data
        future = client.call_async(request)
        while not future.done():
            time.sleep(0.01)
        result = future.result()
        print(f"{name}: {result.success} {result.message}")
        return result.success

    def joints(self, q, finger=None, goal_id=""):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = goal_id
        msg.name = ARM + ([FINGER] if finger is not None else [])
        msg.position = [float(v) for v in q] + ([float(finger)] if finger is not None else [])
        return msg


def move_to(node, q_goal, finger=None, timeout=10.0):
    """Move, then confirm: plan, check the answer, arm, execute, wait."""
    while node.goal_pub.get_subscription_count() == 0:
        time.sleep(0.05)                                   # wait for discovery, or the goal is lost
    goal_id = f"mysim-{int(time.time() * 1000)}"
    node.goal_pub.publish(node.joints(q_goal, finger, goal_id))
    t0 = time.monotonic()
    while (node.status.get("last_plan") or {}).get("id") != goal_id:
        if time.monotonic() - t0 > timeout:
            raise TimeoutError("no answer from the commander")
        time.sleep(0.05)
    plan = node.status["last_plan"]
    if not plan["ok"]:
        print("rejected:", plan["reason"])
        return False
    print(f"plan ok: {plan['duration']} s, TCP up to {plan['max_tcp_speed']} m/s")
    if not (node.call("arm", True) and node.call("execute")):
        return False
    time.sleep(0.3)                                        # let the "executing" status arrive
    while node.status["state"] == "executing":
        time.sleep(0.1)
    print("result:", node.status["state"], "-", node.status["message"])
    return node.status["state"] == "armed"


def follow_demo(node, seconds=10.0):
    """Live follow: ±0.1 rad sine on joint 1 around the current pose (0.13 rad/s, well under the caps)."""
    q0, f0 = list(node.q), node.finger
    target = {"q": q0}
    stop = threading.Event()

    def stream():                                          # keep streaming, even when the target is still
        while not stop.is_set():
            node.follow_pub.publish(node.joints(target["q"], f0))
            time.sleep(1 / 30)

    node.call("follow", True)
    threading.Thread(target=stream, daemon=True).start()
    time.sleep(0.3)                                        # first targets must arrive before arming
    try:
        if not node.call("arm", True):                     # target == robot, so arming does not move it
            return
        t0 = time.monotonic()
        while (t := time.monotonic() - t0) < seconds:
            q = list(q0)
            q[0] += 0.1 * math.sin(2 * math.pi * t / 5.0)
            target["q"] = q
            if node.status.get("follow_blocked"):
                print("blocked:", node.status["follow_blocked"])
            if node.status["state"] != "following":
                print("stopped following:", node.status["message"])
                break
            time.sleep(0.05)
    finally:
        node.call("stop")                                  # brake + disarm
        stop.set()
        node.call("follow", False)


def main():
    rclpy.init()
    node = Client()
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    while node.q is None or node.status is None:
        time.sleep(0.1)                                    # wait for robot states and the commander
    print("commander:", node.status["state"], "| dry_run =", node.status["dry_run"],
          "| controller:", node.status["controller_state"])
    follow_demo(node)
    # move_to(node, [0.0, -0.785398, 0.0, -2.356194, 0.0, 1.570796, 0.785398], finger=0.04)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
```

The Isaac twin's own client is `twin/commander_ui.py` (class `CommanderLink` + the panel logic), and `robot_side/fr3_twin_commander/fr3_twin_commander/check.py`
is a scripted end-to-end test of every rule above.

---

## 9. Testing without the robot (on your own machine, nothing on rebelfranka)

Copy `robot_side/fr3_twin_commander` into a Jazzy colcon workspace on your machine. It needs `control_msgs`, `controller_manager_msgs`, `std_srvs`, `trajectory_msgs` and numpy. Then run everything on a **test domain**, localhost only:

```bash
export ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST   # never 0
ros2 run fr3_twin_commander mock_robot &                          # fakes franka_ros2 (states, JTC, gripper, controller manager)
ros2 launch fr3_twin_commander commander.launch.py dry_run:=false
ros2 run fr3_twin_commander check --expect-motion                 # move-then-confirm checks
ros2 run fr3_twin_commander check --follow --expect-motion        # live follow checks
# then point your simulator / client at domain 77
```

`mock_robot --controller-state inactive` behaves like a controller that failed to start, so you can test the refusal.

Against the real rebelfranka, test with the **dry-run** commander first (domain 0, §3 B without `dry_run:=false`). Only then ask whoever is
responsible for the robot to start it with `dry_run:=false`.

---

## 10. Troubleshooting

| Symptom | Cause / fix |
|---|---|
| No topics from rebelfranka | ufw rule (§2.3), domain / RMW / discovery range (§2.1), `ros2 daemon stop` |
| `status` never arrives | commander not running, or subscriber not TRANSIENT_LOCAL + RELIABLE |
| Goals get no answer | goal published before discovery (wait for subscription count), or a best-effort publisher |
| "no fresh robot joint states (is franka_ros2 running?)" | the commander reads `/franka/*` only: mode (B) must run (fr3_state_publisher is not enough) |
| "fr3_arm_controller is inactive / not active" | robot was "User stopped" when franka_ros2 started: release the stop button, restart franka_ros2 |
| "no answer from /controller_manager" | franka_ros2 not running / crashed |
| Arm refused: "target is X rad away from the robot" | in follow mode, stream the **current measured pose** first, then arm |
| Follow keeps disarming: "no target from the twin for 0.5 s" | streaming stopped or Wi-Fi latency: `ping <robot-pc>` (should be 3–8 ms), disable Wi-Fi power saving |
| "robot moved X rad since planning: plan again" | re-publish the goal and execute within 120 s |
| `follow_blocked` set | the reason says which check failed. Move the target back, or reset it to the robot pose |
| Robot doesn't move, everything says OK | `status.dry_run == true` |
| rebelfranka unreachable / froze | it has frozen on its own before (it predates this project): power-cycle |

# fr3_twin_commander

The only path from the Isaac Sim digital twin to the real FR3. The twin proposes a goal; this node
plans it from the robot's **measured** joints, checks it, and executes it only after an explicit
arm + execute. It is deployed in `~/fr3_ws/src` on the robot laptop (`rebelfranka`).

## What it checks (every plan)

- Goal within the URDF joint limits minus 0.05 rad.
- Whole path, every 20 ms: every moving link's collision mesh (and the fingers) stays ≥ 1 cm above the table,
  the TCP stays in the workspace box, and no pair of Franka's self-collision capsules overlaps
  (franka_description `with_sc` model, pairs from its SRDF).
- Timing: joint-space quintic, ≤ 0.5 rad/s per joint, ≤ 1 rad/s², TCP ≤ 0.1 m/s, 1-30 s.

## What it requires before motion

`dry_run:=false` at launch (the default `true` never creates an action client), armed (`~/arm`, auto-disarm
after 5 min idle, on stop, on any fault), a plan younger than 2 min, the robot still at the plan's start
(0.01 rad), and fresh joint states. During motion it cancels if the robot deviates > 0.1 rad from the plan
or joint states stop. **These are software checks, not safety functions**: the robot's stop device,
Desk safety configuration and an operator watching the robot remain required.

## Live follow

`~/follow true`, then `~/arm true`. Arming is refused unless the newest `follow_goal` is within 0.02 rad of the robot,
so arming never moves it. While the state is `following`, each tick (10 Hz) works like this:
- The newest target becomes a smooth motion (`follow.py`), starting from the commanded position **and velocity**. It is acceleration limited and stays under the same speed caps as plans.
- The commander checks the whole motion pose by pose: joint limits, table, workspace box and self-collision.
- It then streams the motion to `/fr3_arm_controller/joint_trajectory`.

Each streamed motion ends at rest at a checked pose, as jazzy's JTC requires. If the commander dies, the robot finishes that motion and stops.

Targets the commander does not follow directly:
- A target that fails a check is not followed, and `status.follow_blocked` gives the reason.
- A target more than `follow_max_lead` (0.6 rad) ahead is approached in steps.
- A target that jumps more than `follow_max_jump` (1 rad) is refused.

It brakes (2 rad/s²) and disarms in these cases:
- Stop, disarm, or follow off.
- No target for 0.5 s.
- Stale joint states.
- A deviation of more than 0.1 rad from the commanded motion.
- Shutdown (Ctrl-C).

The gripper follows once its target has been still for 0.3 s, one command at a time.

## Modes

`~/mode/idle`, `~/mode/twin` and `~/mode/freedrive` (`std_srvs/Trigger`) switch the arm controller in the
controller manager:
- idle: no controller;
- twin: `fr3_arm_controller` (`~/mode/follow` is an alias, the earlier name);
- freedrive: `gravity_compensation_example_controller`.

The commander disarms first. Except into idle, it refuses while the arm moves faster than
`mode_still_velocity`. Arming, Execute and live follow need the twin mode. In a hand mode (`hand_modes`: freedrive, haptic) `~/stop` also
switches to idle, so the arm holds still. `~/gripper/open` and `~/gripper/close` move the gripper in any
mode, unless a plan runs or live follow drives it. `~/status` carries `mode`, `modes`, `twin_mode`,
`hand_modes` and `mode_switching`. `twinctl mode <name>` / `twinctl status` call these from a shell.
This is what `fr3twin` uses (see `fr3_twin_bringup`).

## Run (on rebelfranka)

Normally `fr3twin start --mode twin [--live]` (package `fr3_twin_bringup`). By hand:

```bash
source ~/workspace/franka_ros2_ws/install/setup.bash   # franka_ros2
source ~/fr3_ws/install/setup.bash
# 1. robot driver with the trajectory controller (FCI must be free: stop fr3_state_publisher and Telekinesis)
ros2 launch franka_fr3_moveit_config moveit.launch.py robot_ip:=<fci-ip> use_rviz:=false
# 2. commander: dry run first, then dry_run:=false once the twin workflow looks right
ros2 launch fr3_twin_commander commander.launch.py              # dry run
ros2 launch fr3_twin_commander commander.launch.py dry_run:=false
```

## Interfaces (`/twin_commander/...`)

| Name | Type | |
|---|---|---|
| `goal` | `sensor_msgs/JointState` | in: `fr3_joint1..7` (+ `fr3_finger_joint1`, per-finger m); `header.frame_id` = goal id |
| `plan` | `trajectory_msgs/JointTrajectory` | out (latched): accepted plan |
| `status` | `std_msgs/String` (JSON) | out (latched, 2 Hz): state, message, last plan result, robot joints |
| `arm` | `std_srvs/SetBool` | arm / disarm |
| `execute`, `stop` | `std_srvs/Trigger` | run the latest plan / cancel (or brake) and disarm |
| `follow` | `std_srvs/SetBool` | live follow mode on / off (always disarms) |
| `follow_goal` | `sensor_msgs/JointState` | in: live target, same fields as `goal`, streamed by the twin at 30 Hz |

Controller side: `/fr3_arm_controller/follow_joint_trajectory` (franka_ros2 `fr3_arm_controller`) and
`/franka_gripper/gripper_action` (`GripperCommand`, position = width / 2; closing grasps with 20 N).

## Offline test (no robot)

```bash
export ROS_DOMAIN_ID=77   # never 0: mock_robot refuses the robot's domain
ros2 run fr3_twin_commander mock_robot &
ros2 run fr3_twin_commander relay &          # the twin reads the robot through /twin_relay/...
ros2 launch fr3_twin_commander commander.launch.py dry_run:=false
ros2 run fr3_twin_commander check --expect-motion
```

`check` without `--expect-motion` runs the planning checks and a dry-run execute. `check --follow [--expect-motion]`
tests live follow instead.

`urdf/` is generated by the twin project's `scripts/generate_urdf.sh` from franka_description 2.9.0
(Apache-2.0, see `urdf/franka_description/LICENSE`).

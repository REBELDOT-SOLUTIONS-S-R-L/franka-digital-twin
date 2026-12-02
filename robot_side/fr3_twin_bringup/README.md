# fr3_twin_bringup

The robot-side stack of the digital twin in one launch, and `fr3twin`, the script that starts it on
the robot PC (`rebelfranka`).

## fr3twin

`./run.sh deploy-robot` links it to `~/.local/bin/fr3twin`.

```bash
fr3twin start                     # mode idle, commander in DRY RUN; Ctrl+C stops everything
fr3twin start --mode freedrive    # the arm floats as soon as it starts: hold it or keep it clear
fr3twin start --live --bg         # commander can move the robot; runs in the background (survives logout)
fr3twin mode freedrive            # or: idle, twin (the twin's panel tabs switch these too)
fr3twin status                    # robot reachable? who holds FCI? mode, commander state
fr3twin logs                      # follow a --bg stack's output
fr3twin stop                      # brakes and disarms, then stops the stack
```
Other `start` options: `--foxglove` and `--cameras` start `fr3_foxglove` and `fr3_cameras` too, and
`--fake` uses ros2_control's mock hardware and never contacts the robot.

### Checks before starting
`start` refuses to run when any of these fails:
- The robot doesn't answer on <fci-ip>. It also checks that Desk answers.
- A process on this PC already holds FCI (the robot accepts one client). It names the process, for
  example the Telekinesis app running a job, or `fr3_state_publisher`.
- Another `ros2_control_node` is running (`example.launch.py`, `moveit.launch.py`).
- `fr3_state_publisher` or the twin stack itself is already running.

What it can't check: in Desk, the joints must be unlocked, FCI activated and the stop button released.

It sources `/opt/ros/jazzy`, then `~/workspace/franka_ros2_ws/install`, then `~/fr3_ws/install`, in bash.
Override the robot address or the workspaces with `FR3_IP`, `FRANKA_ROS2_WS` and `FR3_TWIN_WS`.
`--bg` runs the launch as the systemd user unit `fr3twin`. Stopping it sends SIGINT to `ros2 launch`,
so the commander brakes and disarms before the driver goes down.

## Modes

The launch starts one controller manager with every arm controller loaded. Only one is active at a
time, and that choice is the **mode**:

| Mode | Active controller | Who moves the arm |
|---|---|---|
| `idle` | none: libfranka control stops and the robot holds its position | nobody |
| `twin` | `fr3_arm_controller` (joint trajectory, effort interface, PD 600/30) | the twin, through `fr3_twin_commander` (the panel's Plan and Follow tabs) |
| `freedrive` | `gravity_compensation_example_controller` (zero torque on top of the robot's gravity compensation) | your hand |
| `haptic` | `fr3_haptic_controller` (freedrive + a spring toward the twin's arm where a scene object blocks it) | your hand; the twin's objects push back |

All of them write the effort interface, so a switch is one atomic `switch_controllers` call. The
driver keeps running and FCI stays connected.

The commander does the switching (`/twin_commander/mode/<name>`, `std_srvs/Trigger`):
- It disarms first and brakes a live follow.
- Unless the target is `idle`, it refuses while the arm moves faster than 0.05 rad/s, so a
  controller never takes over a moving arm.
- It reads the mode back from the controller manager, so a switch made elsewhere also shows up in
  the twin.
- Mode switches work in a dry run too. They decide who may move the arm, but don't send motions.

In the twin, the panel's tabs pick the mode: Monitor = idle, Plan and Follow = twin, Freedrive = freedrive.
Haptic tab = haptic. In freedrive and haptic, STOP also switches to idle (the arm holds still). `follow` is still accepted as the old name of `twin`.

## What the launch starts

`ros2 launch fr3_twin_bringup twin.launch.py` takes these arguments: `mode`, `dry_run` (default `true`),
`robot_ip` (the FCI address; `fr3twin` passes `FR3_IP`), `use_fake_hardware`, `load_gripper`, `foxglove` and `cameras`.

It starts:
- `ros2_control_node` with `FrankaHardwareInterface`. Joints go to `/franka/joint_states`, and the
  controllers are in `config/controllers.yaml`.
- `joint_state_broadcaster` and `franka_robot_state_broadcaster`.
- `franka_gripper` on `/franka_gripper/...`.
- `robot_state_publisher`.
- `joint_state_publisher`, which merges the arm and gripper into `/joint_states` at 30 Hz.
- `fr3_twin_commander`.

MoveIt and RViz are not started, because the commander plans by itself. The robot description is the
same as `franka_fr3_moveit_config`'s (`franka_bringup/urdf/franka_arm.urdf.xacro`, Franka Hand).

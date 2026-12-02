# Franka Research 3 digital twin (Isaac Sim 5.1 + ROS 2 Jazzy)

An Isaac Sim scene of the lab FR3: the robot with its Franka Hand, bolted to a white
table that is 74 × 74 cm and 75 cm high (top surface at z = 0.75 m). The ROS 2 bridge is
enabled. The twin mirrors the real robot through its computer `rebelfranka` (<robot-pc>).

![scene](logs/scene.png)

## Run

```bash
./run.sh            # = ./run.sh sim: WebRTC stream; connect the Isaac Sim WebRTC Streaming Client to the printed IP
./run.sh headless   # no rendering output, ROS 2 only
./run.sh gui        # local window (needs a display)
./run.sh ros-check  # in a second terminal: end-to-end ROS 2 test (--mirror: follow quality vs the robot)
```

`sim` advertises the workstation's LAN address (<workstation-ip>) on TCP 49100 / UDP 47998, the
same as `g1-manus-teleop/run-webrtc.sh`. Override it with `PUBLIC_IP=...`. The stream shows the full Isaac Sim UI (menus, Stage, Property, Console), not just the viewport. Do not run it while another
project is streaming on port 49100.
Extra options: `--duration SECONDS`, `--screenshot FILE.png`, `--config PATH`.

## ROS 2

The twin uses the same ROS settings as the robot computer `rebelfranka`, which uses the Jazzy defaults:
**`ROS_DOMAIN_ID=0`, `rmw_fastrtps_cpp` (FastDDS), `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`**.
Both machines are on <lab-subnet>, and rebelfranka's firewall allows the workstation.

| Topic | Type | Direction | Content |
|---|---|---|---|
| `/tracking/joint_states` | `sensor_msgs/JointState` | robot → sim | real joints from `fr3_state_publisher` on rebelfranka (mirror source) |
| `/isaac/joint_states` | `sensor_msgs/JointState` | sim → ROS | simulated positions, velocities and efforts, ~80 Hz |
| `/isaac/joint_command` | `sensor_msgs/JointState` | ROS → sim | joint targets by name (overridden while the mirror source streams) |
| `/isaac/tf` | `tf2_msgs/TFMessage` | sim → ROS | `World → base → fr3_link0 … fr3_link8, fr3_hand, fr3_hand_tcp, fingers` |
| `/clock` | `rosgraph_msgs/Clock` | sim → ROS | off by default: domain 0 is shared by the whole lab network |

Everything the twin publishes is under `/isaac` (`ros2.namespace`). It never publishes anything the real
robot consumes. Joint names are identical to the real robot (`fr3_joint1..7`, `fr3_finger_joint1/2`).

### Mirroring the real robot

The source is the read-only `fr3_state_publisher` in `~/fr3_ws` on rebelfranka. It only calls libfranka's
`Robot::read()` and `Gripper::readOnce()`, so it cannot move the robot. Its launch file remaps the output
to `/tracking/joint_states`, which the twin subscribes to (`ros2.mirror` in the config).
Positions and velocities drive the sim. The message's efforts are measured torques and are ignored.
The subscriber keeps only the newest message, because the robot publishes faster than the sim ticks.

Start it on rebelfranka. FCI serves **one client at a time**, so first check that nobody is using the robot
(Desk, the Telekinesis app on :8080, scripts):

```bash
ssh -i ~/.ssh/id_ed25519_franka_migration rebelfranka@<robot-pc>
source ~/fr3_ws/install/setup.bash
ros2 launch fr3_state_publisher fr3_state.launch.py robot_ip:=<fci-ip>          # real robot (read-only)
ros2 launch fr3_state_publisher fr3_state.launch.py use_fake_hardware:=true launch_bridge:=false   # no robot: sine sweep
```

Then `./run.sh` here, and `./run.sh ros-check --mirror` to measure how closely the twin follows.

Note: in that launch file, `robot_state_publisher` still listens on `/joint_states`, so its `/tf` gets no joint
data since the remap. The twin does not use it. Scripts that move the robot through the Telekinesis
`FR3StateRelay` keep `/tracking/joint_states` flowing, so the twin keeps following during their motions.

Isaac Sim runs on Python 3.11, and the host's `/opt/ros/jazzy` is built for Python 3.12.
So `run.sh` never sources system ROS. It uses the Jazzy libraries bundled with `isaacsim.ros2.bridge`
(`python -m twin.ros_env` prints the exact environment). Any environment values you set yourself for
`ROS_DOMAIN_ID`, `RMW_IMPLEMENTATION` or `ROS_AUTOMATIC_DISCOVERY_RANGE` take precedence.

## On the robot PC: `fr3twin` and modes

One command on rebelfranka starts everything the twin needs. It runs the driver, the gripper, the
broadcasters and `fr3_twin_commander` from one launch (`robot_side/fr3_twin_bringup`), with one FCI connection:
```bash
fr3twin start                     # mode idle, commander in DRY RUN; Ctrl+C stops everything
fr3twin start --mode freedrive    # move the arm by hand; the twin mirrors it
fr3twin start --live --bg         # commander can move the robot; background, survives logout
fr3twin mode idle|twin|freedrive|haptic
fr3twin status | logs | stop
```
Before starting, it checks that the robot answers and that nothing on the PC holds FCI (Telekinesis job,
`fr3_state_publisher`, another driver). If something does, it names it.
`./run.sh deploy-robot` installs it to `~/.local/bin/fr3twin`.

The **robot mode** is which arm controller runs:
- **idle:** none; the robot holds its position.
- **twin:** `fr3_arm_controller`; the twin moves the robot (Plan and Follow below). `follow` is accepted as its earlier name.
- **freedrive:** gravity compensation; you move the arm by hand.
- **haptic:** `fr3_haptic_controller`; you move the arm by hand, and scene objects in the twin push back (see below).

Switching never restarts the driver. The commander disarms first and refuses to switch, except to idle, while the arm moves.
Details are in `robot_side/fr3_twin_bringup/README.md`.

Whether the commander may move the robot at all is decided **on rebelfranka**. `fr3twin start` gives
*simulation only*: everything is planned and checked, but nothing is sent. `fr3twin start --live` lets it move the robot.
The twin's header shows which one is running, and the twin cannot change it.

## The twin's panel

![panel](logs/follow_panel.png)

The *FR3 Twin* panel is docked right of the viewport. Its parts, top to bottom:
- **Header (always visible):**
  - the robot stack's connection;
  - **SIMULATION ONLY** (orange) or **LIVE ROBOT** (red);
  - joint age, gripper opening and TCP position;
  - a full-width **STOP**.
- **Mode tabs**, one choice for everything:

| Tab | Robot mode | The real arm is moved by | Shown in the sim | Controls |
|---|---|---|---|---|
| **Monitor** | idle | nobody (it holds still) | the mirror only | gripper Open / Close |
| **Plan** | twin | the twin, after you confirm | orange target arm + gripper | Target, Joints, Plan, Preview, Execute |
| **Follow** | twin | the twin, continuously | orange gripper; the target arm only while the robot lags or the target is refused (red) | Target, Joints, Start following / Pause |
| **Freedrive** | freedrive | your hand | the mirror only | gripper Open / Close |
| **Haptic** | haptic | your hand; scene objects push back | the mirror only | stiffness slider, contact, gripper Open / Close |

- **Mode changes from elsewhere show up.** The tabs show the commander's mode, so a change made with `fr3twin mode`,
  or by STOP, appears in the panel. A refused switch (for example, the arm is moving) falls back after a few seconds,
  and the reason is in the log.
- **STOP** brakes and disarms in every mode. In Freedrive and Haptic it also switches to Monitor, so the arm holds still.
- **Scene objects** (every mode):
  - *+ Box*, *+ Cylinder* and *+ Sphere* put an object with a collider on the table in front of the robot, already selected.
    Move it with W, rotate with E, scale with R.
  - *Fixed in place* (default) makes it a static collider that the simulated arm can neither push nor pass through.
    Unchecked, it is a 0.2 kg rigid body that falls and can be pushed.
  - *Delete selected* and *Delete all* remove objects. *Save layout* writes `config/objects.yaml`, which loads at startup.
  - Isaac Sim's own menus work too: *Create > Shape*, then right-click > *Add > Physics > Collider*, or *Rigid Body with
    Colliders Preset*. The twin now loads Isaac Sim's physics UI (`omni.physx.bundle`) whenever a window or stream is shown.
    Objects made this way are not saved by *Save layout*.
  - The commander's own checks (Plan, Follow) still only know the table, not these objects.
- **Forces** (every mode): *Show* turns a heatmap on the mirrored arm on or off, and the menu picks what it shows:
  - **External force:** each link *i* is coloured by joint *i*'s estimated external torque (blue = 0, yellow,
    red = 15 N·m on joints 1–4, 5 / 5 / 3 on the wrist), and the gripper by the external force there. An arrow from
    the gripper (a solid arrow: shaft + cone) shows that force (1 cm per N, 10–30 cm). Franka measures torque per joint, not where a push lands, so a push
    on link 5 colours joints 1–5: the colours tell how much each joint feels, not the exact spot.
  - **Joint load:** each link *i* is coloured by |measured torque of joint *i*| / its limit (87 / 12 N·m), red = 100 %.
  - **Sim contacts** (Haptic only, its own checkbox): where the simulated arm touches a scene object, a disk lies on
    the touched surface (it shows on both sides, so it stays visible around the gripper even against a wall).
    Contact points closer than 9 cm (whose disks would overlap) merge into one disk; two parts of the arm touching give two disks. The disk
    grows with the zone's spread (4.5–15 cm radius) and is coloured by its total simulated force (red = 200 N).
    The sim arm's drives push hard, so these forces are the simulation's, not the real arm's.
  - The legend shows the colour scale. The line under it shows the peak joint and the gripper force (or the load %).
  - The data comes from `franka_robot_state_broadcaster` (convenience topics at 50 Hz in `fr3_twin_bringup`).
- **Message log:** the last six messages, newest first, with refusals highlighted.

## Haptic mode: feel the twin's objects

![haptic](logs/haptic_panel.png)

1. Add **fixed** objects (*Scene objects*, *+ Box* ...), and place them where the arm can reach them, not inside it.
2. Choose the **Haptic** tab. On the robot, `fr3_haptic_controller` takes over: it is freedrive, plus a spring.
3. Move the arm by hand. The simulated arm mirrors it. Where a fixed object blocks the simulated arm, the real arm
   is pushed back toward it, so you feel the object. Movable objects get pushed away instead.
4. **Stiffness** scales the spring from 0 to 400 %. 100 % (the default) is 100 N·m/rad on joints 1–4, a soft wall
   you can push through; the value next to the slider is the stiffness of joints 1–4. The red bar is the robot's
   torque (full = 20 N·m), and *Contact* shows how far into an object you are. A warning appears only when the
   robot's spring is off (simulation stopped, no data, sim and robot too far apart).

How it works:
- Each frame the twin sends **sim arm − real arm** to `/fr3_haptic_controller/error`. The "real arm" here is the
  target the mirror gave the simulated arm, so Wi-Fi lag cancels. This error is about 0 while the arm moves freely,
  and equals how far you are into an object while it is blocked.
- At 1 kHz the controller applies `stiffness × (error beyond a 0.01 rad deadband) − light damping`, capped at
  20 N·m (joints 1–4) and 8 / 8 / 5 N·m, and changing by at most 300 N·m/s.
- The spring fades out, leaving plain freedrive, when:
  - the twin's data is older than 0.25 s;
  - the sim and the robot differ by more than 0.35 rad;
  - you leave the tab.
  It ramps in over 0.5 s, so it never kicks.
- The simulated arm no longer collides with the sim table, only with scene objects: the real table already stops the
  real arm. An object placed *into* the arm makes physics push the simulated arm out, and the robot follows that push.
- Details: `robot_side/fr3_haptic_controller/README.md`.

## Moving the real robot: move, then confirm

![target arm](logs/commander_selftest.png)

The orange, translucent **target arm** is what you want the robot to do. The white arm keeps mirroring the real robot.
Nothing moves the real robot except **`fr3_twin_commander`** on rebelfranka (`~/fr3_ws/src/fr3_twin_commander`,
source in `robot_side/`). The twin only proposes goals. The commander plans each goal from the robot's **measured** joints and checks it.
- Joint limits.
- Whole-path clearance of every moving link's collision mesh above the table.
- Franka's self-collision capsules.
- A TCP workspace box.
- Speed caps: 0.5 rad/s per joint and 0.1 m/s at the TCP.

It moves the robot only after Execute is clicked twice (the second click within 3 s). During motion it cancels if the robot deviates from the plan or
joint states stop.

**In the twin**, choose the **Plan** tab:
- **Target.** *Target = robot* starts from the real pose. The orange gripper (`/World/gripper_target`) is the goal for the hand: click it and drag it (W = move, E = rotate).
  - The snap menu sets the viewport's snap tool. *Snap to surface* puts the gripper on the surface under the cursor and turns it to approach that surface head-on. *Snap to object centre* puts the TCP on an object's origin. *Snap off* is the default.
  - The target arm follows by IK, and the panel shows when the pose is unreachable.
- **Joints.** One slider per joint (degrees) plus the gripper opening (mm). These sliders and the gripper move together.
- **Plan.** *Plan* asks the commander, which answers with a green TCP path and the duration, or the reason it refuses. *Preview* plays the motion on the target arm, and *Loop* repeats it. Any change to the target afterwards invalidates the plan.
- **Execute.** The first click turns it amber ("Click again to run 2.3 s"), and a second click within 3 s runs the plan. The panel arms the commander, executes, and disarms again when the motion ends. When Execute can't run, it says why (no plan, target changed, executing). The bar sweeps while planning and fills while the robot moves.

**On rebelfranka.**
```bash
fr3twin start --mode twin          # simulation only: plans and validates, cannot move anything
fr3twin start --mode twin --live   # real motion, after the simulation-only run looks right
```
The mirror follows `/franka/joint_states` and `/franka_gripper/joint_states` while this stack runs.
The older two-launch way (`franka_fr3_moveit_config moveit.launch.py` plus `fr3_twin_commander commander.launch.py`)
still works, but has no modes.
`./run.sh deploy-robot` copies and builds the robot-side packages on rebelfranka (`robot_side/deploy.sh`). It starts nothing.
Limits live in `robot_side/fr3_twin_commander/config/commander.yaml`. Details are in `robot_side/fr3_twin_commander/README.md`.

## Moving the real robot: live follow

![live follow](logs/follow_panel.png)

1. Choose the **Follow** tab. The target jumps to the robot's current pose.
2. Click **Start following**. The panel first puts the target back on the robot, then arms. Starting never moves the robot, because the commander refuses to arm unless the target is at the robot (0.02 rad).
3. Move the target: drag or snap the gripper, or use the joint and grip sliders. The real robot follows.
   - The bar shows how far the robot trails the target.
   - The orange target arm appears only while the robot lags behind the target. It turns red when the target is refused.
   - The speed caps are the same as for plans (0.5 rad/s per joint, 1 rad/s², 0.1 m/s at the TCP), so a fast drag leaves the robot behind; it catches up.
   - The gripper moves once its target has been still for 0.3 s.
4. **Pause**, **STOP**, or another tab brakes the robot (2 rad/s²) and disarms.

How it works:
- The twin streams its target to `/twin_commander/follow_goal` at 30 Hz.
- At 10 Hz the commander turns the newest target into a smooth motion. The motion starts from what the robot is currently commanded to do (position and velocity), so the robot never jerks when the target changes.
- The commander checks the whole motion with the same checks as a plan (joint limits, table, workspace box, self-collision). It then streams the motion to `fr3_arm_controller`'s `joint_trajectory` topic.
- Every streamed motion ends at rest at a checked pose. If the commander dies, the robot finishes that motion and stops.

Targets that are not followed:
- **A target that fails a check** turns the target **red**, and the panel says why. The robot finishes the last checked motion and stops. Move the target back, or press *Target = robot*.
- **A target that jumps more than 1 rad in one go** is refused. This catches an arm flip or a slider click far away.
- **A target far ahead** is approached in steps.

The commander also brakes and disarms in these cases:
- Targets stop arriving for 0.5 s (the twin was closed or the network dropped).
- The robot deviates 0.1 rad from the commanded motion.
- Joint states go stale.

On rebelfranka the commands are the same as for move-then-confirm (`fr3twin start --mode follow [--live]`). A dry run computes and checks everything but sends nothing.

These checks are software, not safety functions. The robot's own stop device, the Desk safety configuration and an
operator watching the robot remain required. Not checked: obstacles other than the table (objects, the cameras on
tripods, the robot's cables), and contact forces.

## Foxglove dashboard (read-only)

The backend runs on rebelfranka and is started with `ros2 launch fr3_foxglove foxglove.launch.py` (package `robot_side/fr3_foxglove`).
In Foxglove on this workstation, choose *Open connection → Foxglove WebSocket* with **`ws://<robot-pc>:8765`**.
Then import the layout **`foxglove/fr3_dashboard.json`**. It contains:
- the 3D arm with the TCP axes and a grid on the table top;
- plots of joint positions and joint velocities;
- the gripper width;
- the commander status.

`fr3_viz` merges whichever robot source is live and publishes the results under `/fr3`:
- **Sources:** `/tracking/joint_states` from `fr3_state_publisher` at 100 Hz, or franka_ros2's combined `/joint_states` (arm + gripper) at 30 Hz.
- **Outputs:**
  - `/fr3/joint_states`: positions, velocities and measured torques.
  - `/fr3/tcp_pose`.
  - `/fr3/gripper_width`.
  - `/fr3/robot`: the arm meshes, posed by the same FK as the twin, so it works with or without a TF tree.

It skips franka_ros2's 1 kHz `/franka/joint_states`: decoding that in Python costs about half a CPU core on the robot PC.
The bridge serves the meshes (`package://franka_description/...`).

**The bridge is read-only.** It offers only the `connectionGraph` and `assets` capabilities, so a Foxglove client cannot publish,
call services or set parameters, and cannot reach the arm controller's topics. A client publish attempt is answered with
"Server does not support clientPublish capability". Only the dashboard's topics are exposed (see `TOPICS` in the launch file).

On rebelfranka:
```bash
source ~/fr3_ws/install/setup.bash
ros2 launch fr3_foxglove foxglove.launch.py        # foreground; Ctrl+C stops it
# when also running fr3_state_publisher, start it without its own bridge (it would take port 8765):
ros2 launch fr3_state_publisher fr3_state.launch.py robot_ip:=<fci-ip> launch_bridge:=false
```
This bridge only accepts the Foxglove SDK protocol (`foxglove.sdk.v1`), which recent Foxglove releases use.

## Cameras

`robot_side/fr3_cameras` publishes the two cameras on rebelfranka as ROS 2 topics, with the telekinesis-fr3
hand-eye calibrations as TF (details in its README):
- **Wrist webcam:** `/wrist_camera/image_raw/compressed` (the camera's own 1280x720 JPEGs at 30 Hz),
  `/wrist_camera/image_raw` (decoded only while subscribed), `/wrist_camera/camera_info`, and the frame
  `fr3_link8 -> wrist_camera_optical_frame`.
- **RealSense D435 (tripod):** `/realsense/color/image_raw`, `/realsense/aligned_depth_to_color/image_raw`
  (640x480 at 30 Hz; `/compressed` and `/compressedDepth` variants), and the frame `fr3_link0 -> realsense_link`.

```bash
source ~/fr3_ws/install/setup.bash
ros2 launch fr3_cameras cameras.launch.py      # on rebelfranka; realsense:=false / wrist:=false / pointcloud:=true
```
The cameras can only be opened by one program: stop this before using them from telekinesis-fr3, and the
other way round. From the workstation, over Wi-Fi, use the compressed topics only.

## Robot model

`assets/fr3/` is generated from the **same `franka_description` 2.9.0 checkout the real driver uses**
(`/home/roboticslab/franka/ws/src/franka_description`, xacro args `robot_type:=fr3 hand:=true ee_id:=franka_hand`).
Kinematics, inertials, joint limits and meshes therefore match the real robot. Rebuild it after changing that checkout:

```bash
./run.sh build-robot    # scripts/generate_urdf.sh (host xacro) + scripts/build_robot_usd.py (URDF -> USD)
```

Simulation choices (in `config/twin.yaml`):
- Fixed base on the table. The arm uses position drives (10 000 N·m/rad, 100 N·m·s/rad), with torque limits
  from the FR3 datasheet (87 / 12 N·m). The gripper drive is 2000 N/m with a 100 N limit.
  `fr3_finger_joint2` mimics `fr3_finger_joint1`.
- Gravity is disabled on the robot links, as the real FR3 compensates its own gravity. This lets the twin
  track commanded joints without sagging. The trade-off is that published efforts are not real joint torques.
- The URDF's frame-only links (accelerometer frames, `fr3_link8`, `fr3_hand_tcp`) get a 1 g placeholder
  mass, so PhysX does not default them to 1 kg.
- Start pose: the franka_ros2 "ready" pose `[0, -π/4, 0, -3π/4, 0, π/2, π/4]`, gripper open.

## To match the real setup

- **Robot position on the table:** the twin places the base at the table centre, facing +x.
  rebelfranka's lab notes (`~/workspace/telekinesis-fr3/fr3/SETUP.md`) measured the front edge at x = 0.38 m and
  the sides at y = ±0.37 m in the base frame. With a 74 cm deep table, that puts the centre about 1 cm in front of
  the base. The same notes also say the base is "at the back edge", which conflicts with this, so measure to confirm.
  Then set `robot.base_offset_xy` / `robot.base_yaw` and check with `./run.sh ros-check`.
- Table leg size and top thickness are estimates (4 cm legs, 3 cm top). Only the top size and height were specified.

## Verified

- `./run.sh ros-check` passes. Joint states arrive at ~80 Hz, TF publishes 26 frames, and the real-time factor is 1.00.
  A commanded move and the return move both converge within 0.01 rad in under 0.2 s.
- Across machines, with `fr3_state_publisher` on rebelfranka in **fake-hardware mode** (the real robot was not connected):
  `/tracking/joint_states` arrives at 100 Hz. The twin follows with ~10 ms lag, a max arm error of 0.006 rad and a mean
  of 0.001 rad once lag is accounted for. rebelfranka also receives `/isaac/joint_states`.
- Mirroring the **real** robot: you moved the real arm with `fr3_state_publisher` running and the twin followed.
- Commander, without the robot (the real robot has **not** been commanded):
  - `fr3_twin_commander check --expect-motion` against `mock_robot` passes, in Docker here and on rebelfranka.
    It covers rejections (through the table, outside the limits), refusal while disarmed, execute, the gripper, and STOP mid-motion.
  - The twin self-test (`TWIN_COMMANDER_SELFTEST=1 ./run.sh headless`) passes locally against the mock, and **across machines**
    against the deployed commander on rebelfranka in dry run. In dry run, Execute only reports "would send N points".
  - The FK-posed target arm coincides with the physics mirror to 0.0 mm.
- Live follow, without the robot (on this workstation, `mock_robot` + commander on test domain 77, localhost only):
  - `fr3_twin_commander check --follow --expect-motion` passes. It covers:
    - refusing to plan, and refusing to arm with the target off the robot;
    - following 5 cm up plus the gripper to 60 mm;
    - refusing a target through the table, with the robot stopping 17 mm above it;
    - brake and disarm when targets stop;
    - follow off.
  - `check --follow` against a dry-run commander passes: everything is computed and nothing is sent.
  - The twin self-test's live-follow steps pass. They also confirm that the panel's buttons and red tint behave.
  - Stopping the commander (SIGINT) while following publishes a braking trajectory before it exits.
  - The motion generator was tested numerically: acceleration ≤ 1 rad/s², no velocity jump when the target changes, an exact stop at the target, and TCP ≤ 0.1 m/s.
  - Arming and executing are refused unless the controller manager reports `fr3_arm_controller` as **active**. On 2026-11-25 it had failed to start because the robot was "User stopped", and its action server and topic still existed.
  - Not tested against the real `fr3_arm_controller`: its jazzy JTC (4.42) streaming behaviour is mimicked by the mock, including rejecting trajectories that do not end at rest.
- Panel tabs, modes and `fr3twin` (2026-12-02), without the robot:
  - The twin self-test against `mock_robot` (domain 77) passes in full, live and simulation only. It covers:
    - the two-click Execute, a plan running only once, and disarming after the run;
    - in Follow, the target arm hiding when on the robot and showing when away or refused;
    - Start following and Pause;
    - in Freedrive, targets hidden, and STOP switching to Monitor;
    - gripper Open and Close in Monitor;
    - back in Plan, targets shown again on the arm.
  - On rebelfranka, `fr3twin start --fake --bg` with ros2_control mock hardware (domain 77, localhost) works:
    - `fr3twin mode freedrive`, `idle`, `twin` and `follow` (alias) each switch the real controller manager's controllers;
    - STOP in freedrive switches to idle;
    - a second `start` is refused;
    - `fr3twin stop` shuts the stack down.
  - Haptic, against `mock_robot`:
    - a fixed box blocks the simulated arm 11 mm above the box while the "real" arm goes 40 mm in;
    - in free motion, sim − real stays at 0.007 rad, inside the 0.01 rad deadband (the mock reports no velocities,
      which makes the sim drives lag more than with the real robot);
    - the controller stand-in receives the error, and the stiffness slider reaches it;
    - removing the box rejoins the arms;
    - STOP goes to Monitor.
  - `fr3_haptic_controller` on rebelfranka, with ros2_control mock hardware:
    - it builds against `franka_ros2_ws` and activates as robot mode `haptic`;
    - a 0.05 rad error gives 4 N·m at 100 % and 8 N·m at 200 %;
    - the spring ramps in, fades to 0 when the error stops, and stays off over `max_error`.
  - Forces overlay, against `mock_robot` (standing in for `franka_robot_state_broadcaster`):
    - external torque 8 N·m on J4 tints link 4, the others stay blue, and a 20 N push draws the gripper arrow;
    - joint load shows the peak joint (J2 34 % for 30 of 87 N·m);
    - in Haptic, the box gives a contact disk;
    - turning it off restores the arm's own materials.
    - Screenshot: `logs/forces_panel.png`.
  - The torque law has unit tests (`colcon test --packages-select fr3_haptic_controller`).
  - Not yet run against the real robot.
- Cameras (`fr3_cameras` on rebelfranka, 2026-11-26): wrist JPEG 30 Hz (~200 kB), RealSense color and aligned
  depth 30 Hz (compressed ~70 kB / ~100 kB). The published TF reproduces both calibrations exactly (0.0 mm), and
  Ctrl+C shuts it down cleanly. CPU (niced): RealSense ~32%, webcam ~3% (~12% while someone takes the raw image).
- A non-zero base offset and yaw are applied correctly, as seen in the TF `World → base` transform.
- The WebRTC stream mode starts its streaming extensions. Connecting a client has not been tested from here.

## Files

```
run.sh                       launcher (sim | gui | headless | build-robot | ros-check | ros-env | deploy-robot)
config/twin.yaml             table, robot placement/drives, physics rate, ROS 2 settings
scripts/twin_sim.py          scene + ROS 2 OmniGraph (plain Isaac Sim SimulationApp)
scripts/ros_check.py         standalone rclpy test client (bundled Jazzy rclpy)
scripts/generate_urdf.sh     franka_description xacro -> assets/fr3/fr3.urdf + meshes
scripts/build_robot_usd.py   URDF -> assets/fr3/fr3.usd (+ configuration/), drives, masses
twin/                        config loader, ROS environment helper
twin/commander_ui.py         target arm, target marker, commander link, panel modes and actions (rclpy)
twin/panel.py                the "FR3 Twin" panel's widgets (header, mode tabs, per-mode controls, scene objects, message log)
twin/forces.py               Forces overlay: per-link heatmap (external force / joint load), gripper arrow, sim contact disks
twin/haptic.py               Haptic tab's link to fr3_haptic_controller (sim arm - real arm error, stiffness, status)
twin/scene_objects.py        boxes / cylinders / spheres with colliders under /World/objects; layout in config/objects.yaml
twin/commander_selftest.py   scripted panel run (TWIN_COMMANDER_SELFTEST=1); with dry_run:=false use mock_robot only
robot_side/fr3_twin_commander  ROS 2 package for rebelfranka: commander (plans + live follow), kinematics/planner/follow (shared with the twin), mock_robot, check
robot_side/fr3_haptic_controller  ros2_control C++ controller for the Haptic mode (spring toward the blocked twin arm)
robot_side/fr3_twin_bringup  ROS 2 package for rebelfranka: one-launch stack (driver, gripper, controllers, commander) + fr3twin script
robot_side/fr3_foxglove      ROS 2 package for rebelfranka: fr3_viz + read-only foxglove_bridge launch
robot_side/fr3_cameras       ROS 2 package for rebelfranka: wrist webcam + RealSense topics, calibration TF
robot_side/deploy.sh         copy + build the robot-side packages in rebelfranka:~/fr3_ws
foxglove/fr3_dashboard.json  Foxglove layout (3D arm, joint positions / velocities, gripper, commander status)
```

Implementation note: the twin uses Isaac Sim's `SimulationApp` rather than Isaac Lab's `AppLauncher`.
Under `AppLauncher`'s headless experience, the OmniGraph USD schema is not registered, so the ROS 2 graph cannot be created.

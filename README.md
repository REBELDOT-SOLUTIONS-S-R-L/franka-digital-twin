# FR3 digital twin (Isaac Sim 5.1 + ROS 2 Jazzy)

Isaac Sim scene of the lab Franka Research 3 (with Franka Hand, on a 74 × 74 × 75 cm table). The sim mirrors the
real robot over ROS 2, and can move it, plan-and-confirm or live follow, through a checked commander on the robot PC.

![scene](logs/scene.png)

## Modes

Robot mode = which controller runs on the robot. Switching never restarts the driver; the commander disarms
first and refuses to switch (except to idle) while the arm moves.

| Panel tab | Robot mode | Controller | Who moves the real arm |
|---|---|---|---|
| Monitor | idle | none (holds) | nobody |
| Plan | twin | `fr3_arm_controller` | the twin, after a two-click Execute |
| Follow | twin | `fr3_arm_controller` | the twin, continuously |
| Freedrive | freedrive | gravity compensation | your hand |
| Haptic | haptic | `fr3_haptic_controller` | your hand; sim objects push back |

STOP brakes and disarms in every mode; in Freedrive and Haptic it switches to Monitor.

## Panel

![panel](logs/follow_panel.png)

- **Header:** connection, SIMULATION ONLY / LIVE ROBOT, joint age, gripper, TCP, STOP.
- **Plan:** drag the orange gripper target (or the joint sliders); *Plan* returns a path or the reason it is
  refused; *Preview* plays it; *Execute* runs it on the second click within 3 s. A plan runs once.
- **Follow:** *Start following* re-syncs the target to the robot, then arms; the robot tracks the target.
  The target arm shows only while the robot lags, red when the target is refused.
- **Haptic:** stiffness slider (0–400 %, 100 % = 100 N·m/rad on joints 1–4), robot torque bar, contact depth.
- **Scene objects:** add box / cylinder / sphere with colliders, fixed or movable (0.2 kg); *Save layout* writes
  `config/objects.yaml`.
- **Forces:** heatmap on the mirrored arm, blue → yellow → red:
  - *External force:* per-joint external torque (red = 20 N·m; 8 / 8 / 5 on the wrist, the haptic torque limits), plus an arrow for the
    force on the gripper. Franka measures torque per joint, so this shows which joints feel a push, not where it is.
  - *Joint load:* measured torque / joint limit, also as one bar per joint.
  - *Sim contacts* (Haptic only): one disk per contact zone (points within 8 cm merge). Size and colour follow the
    torque the robot pushes back with (red = 20 N·m), also shown as a slider under the legend.
- **Messages:** last six, newest first.
- **Objects from other programs:** spheres, cylinders and boxes published on `/twin/objects`
  (`visualization_msgs/MarkerArray`, base frame) are drawn without colliders and vanish 2 s after the last update.

## Haptic

![haptic](logs/haptic_panel.png)

The twin sends `sim arm − mirrored target` to `/fr3_haptic_controller/error` every frame; it is ~0 in free
motion and equals the penetration when a fixed sim object blocks the sim arm. At 1 kHz the controller applies
`k · deadband(error, 0.01 rad) − d · dq`, clamped to 20 N·m (joints 1–4) / 8, 8, 5 N·m and rate-limited.
The spring ramps in over 0.5 s and fades out when data is older than 0.25 s or the error exceeds 0.35 rad.
The sim arm ignores the sim table (the real table stops the real arm). See `robot_side/fr3_haptic_controller`.

## Setup

Copy `site.env.example` to `site.env` and fill in the robot PC's ssh target and the robot's FCI address.
Then install the robot-side packages on the robot PC:

```bash
./run.sh deploy-robot     # copies + builds robot_side/ in ~/fr3_ws, links fr3twin, writes ~/.config/fr3twin/env
```

ROS 2 settings match the robot PC (Jazzy defaults): `ROS_DOMAIN_ID=0`, FastDDS, discovery range `SUBNET`.
Both machines must be on the same subnet. `run.sh` uses the Jazzy libraries bundled with Isaac Sim (Python 3.11),
not the system `/opt/ros/jazzy`.

## Run

On the robot PC:
```bash
fr3twin start [--mode idle|twin|freedrive|haptic] [--live] [--bg] [--foxglove] [--cameras] [--fake]
fr3twin mode <mode> | status | logs | stop
```
Without `--live` the commander is **simulation only**: it plans and checks but sends nothing. Only the robot PC
decides this; the twin cannot change it. `start` refuses if the robot doesn't answer or something else holds FCI.

On the workstation:
```bash
./run.sh gui        # local window
./run.sh            # WebRTC stream (full Isaac Sim UI); PUBLIC_IP=... to override the advertised address
./run.sh headless   # ROS 2 only
./run.sh ros-check  # end-to-end ROS 2 test (--mirror: mirror quality)
```

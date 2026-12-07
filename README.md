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

## AR (Quest 3 through CloudXR)

The headset shows the twin's robot, tables and objects over the real room. Isaac Sim's AR profile renders the
background transparent; the ground plane is hidden while the session runs. Everything else in the twin (mirror,
ghost arm, plan path, forces tint, `/twin/objects`) is drawn as on the desktop.

```bash
./run.sh xr-runtime   # terminal 1: CloudXR runtime + web client (Isaac Capture, formerly Isaac Teleop, in .cache/)
./run.sh xr           # terminal 2: the twin with a local window, rendering into the headset (--headless: no window)
```

In Meta Quest Browser open the URL that `xr-runtime` prints, pick **AR Immersive**, keep the codec on **AV1**, and
press **Connect**. `xr` and the WebRTC stream (`./run.sh`) both use port 49100, so run one at a time.

**Panel.** A panel appears low and to the left of where you look, and stays there. Pinch it anywhere (or hold
a controller's grip button or trigger on it) to carry it elsewhere; the client's **Start** button brings it back
in front of you. Press a button by pushing it with a fingertip or the controller's tip (cyan dot), or by
pinching / pulling the trigger on it. Green marks what is on (the current page, mode, toggles), grey what is
unavailable. The top row has the pages (*AR view*, *Robot*) and *STOP*.
- *AR view*: **Calibration** (*Table cal* / *Cancel*, *Robot cal* / *Finish*, *Next pose*, *Undo*,
  *Dot adjust*, *Save dot*) and **Scene** (arrows relative to where you look, 5 mm; *Turn L / R*, 0.5°;
  *Tables: on / off*, `xr.show_tables`; *Save layout*).
- *Robot*: the desktop "FR3 Twin" panel's controls (Kit's own windows do not reach the headset). **Mode**
  (the five modes, *Start / Pause follow*, *Grip open / close*), **Plan** (*Plan*, *Preview*, *Execute*: press
  twice, *Confirm!*; *Sync target*; Plan mode only), **Haptic stiffness** (-/+ 25 %), **Forces** (show, kind,
  sim contacts) and **Scene objects** (add, *Fixed*, delete last grabbed / all, *Save layout*). Settings it
  shares with the desktop panel change there too. In Plan and Follow, grab the orange target gripper with the
  controller (grip or trigger) to move it. The status line shows LIVE / DRY RUN, mode, state, gripper width
  and the robot stack's last message.

**Fingertip dot (once per headset).** If the cyan dot does not sit on your real fingertip, turn on
*Dot adjust*, hold the right index finger up in front of you and move the dot onto its tip, then *Save dot*
(`config/xr_device.yaml`). The offset applies to calibration, buttons and grabbing; calibrate again after.

**Table calibration.** Starts with the session: an orange dot marks a corner of the virtual robot table.
Touch that corner of the real table with your right index fingertip, or the right controller's tip if you hold
one (magenta cross), and hold still; the dot turns yellow and the point records after 1.5 s. Lift away (10 cm)
and go to the next corner. A point whose distance to the earlier ones does not match the table (±5 cm) is
rejected. After four corners the twin sits on the real table; fine-tune with *Move: scene*. The controller is
more precise once *Robot cal* has measured where its tip is. The headset's tracking origin changes every
session, so calibrate each time, or set `xr.initial_anchor` if you always start from the same floor mark.

**Robot calibration (most precise).** *Robot cal* does not move the robot; it shows a yellow cross at the end
of the virtual robot's closed fingertips and a magenta one on the right controller. Press *Next pose*: the real
robot moves to the first pose in `xr.robot_calibration.poses` and closes its gripper (touches are not recorded
while the gripper reads open; if it is already closed, the first touch can be where the robot is). Touch the
controller's magenta point to the **real** robot's fingertips' end (touching the virtual one calibrates
nothing) and hold still 1.5 s. Move away, *Next pose*, touch again, holding the controller at a different angle
each time. From touches at two robot poses the scene snaps to the fit; from the third touch the controller's tip
is measured too (saved to `config/xr_device.yaml` on *Finish*, used for table calibration and poking). 4-6
touches are plenty. *Next pose* refuses while a hand or controller (other than the one on the panel) is within
25 cm of the gripper; *STOP* stops the robot. It moves only with `fr3twin start --live`; in a dry run, put the
robot in freedrive and move it by hand instead.

**Objects.** Pinch inside a scene object (or hold a controller's grip button or trigger) to pick it up; it follows your
hand until you let go. Pinch it with the other hand too and pull apart / together to scale it. *Save layout*
writes the object layout. `logs/xr_status.json` shows what the headset reports (hands, head, panel).
Settings: `xr` in `config/twin.yaml` (calibration points, hidden prims, near plane, resolution).

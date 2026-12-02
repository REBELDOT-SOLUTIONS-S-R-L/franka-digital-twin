# fr3_haptic_controller

A ros2_control effort controller for the twin's **Haptic** mode. It is freedrive (zero torque on top of the
robot's gravity compensation) plus a spring that pulls the real arm back to where the twin's arm is, when a
sim object blocks the twin's arm.

## Inputs, from the Isaac Sim twin
- `/fr3_haptic_controller/error` (`sensor_msgs/JointState`): `position` is the sim arm minus the real arm (rad)
  for `fr3_joint1..7`. The twin computes it each frame from the real joints it received, so network lag cancels.
  It is about zero while the sim arm moves freely. While a sim object blocks the sim arm, it is how far the real
  arm has gone "into" the object.
- `/fr3_haptic_controller/stiffness_scale` (`std_msgs/Float64`, transient local) multiplies `k_gains`, from
  0 to `max_scale`. It comes from the twin's stiffness slider and defaults to 1.

## Torque, per joint, at 1 kHz
`tau = gain · k · deadband(error) − d · dq`
- It is clamped to `max_torque`, and changes by at most `max_torque_rate`.
- **Gain** ramps from 0 to the scale over `ramp_time` after activation, so there is never a torque step.
  It fades to 0, which leaves plain freedrive with light damping, when either:
  - the twin's error is older than `stale_timeout` (twin closed, network lost), or
  - any joint's error exceeds `max_error` (the sim and the robot disagree: no spring rather than a pull).
- **Defaults are low:** k = 100 N·m/rad on joints 1–4, then 40 / 25 / 10. Max torque is 20 N·m on joints 1–4,
  then 8 / 8 / 5. The deadband is 0.01 rad.

## Status
`/fr3_haptic_controller/status` (`std_msgs/Float64MultiArray`, 20 Hz):
`[gain, scale, fresh, max |error|, max |tau|, guard]`.

The controller is loaded by `fr3_twin_bringup` and is robot mode `haptic`
(`fr3twin mode haptic`, or the twin's Haptic tab). `test/test_haptic_law.cpp` unit-tests the torque law
(`colcon test --packages-select fr3_haptic_controller`).

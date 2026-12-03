"""Twin side of the Haptic mode (robot side: robot_side/fr3_haptic_controller).

Every frame in the Haptic tab the twin sends the controller

    error = sim arm - real arm   (rad, fr3_joint1..7)

with the real arm taken from the same newest joint states that drive the mirror, so network lag
cancels. While the simulated arm moves freely, the error is about zero. While a scene object blocks
it, the error is how far the real arm has gone "into" the object, and the controller pushes back
with stiffness x error. The stiffness slider sends a scale for the controller's gains (latched).
"""

from __future__ import annotations

import time

import numpy as np
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, Float64MultiArray

from fr3_twin_commander.kinematics import ARM_JOINTS

NS = "/fr3_haptic_controller"
K_BASE = 100.0       # N*m/rad, joints 1-4 at scale 1 (the controller's k_gains[0]; shown next to the slider)
DEADBAND = 0.01      # rad, as the controller's
MAX_ERROR = 0.35     # rad: the controller turns the spring off beyond this
MAX_TORQUE = 20.0    # N*m, the controller's max_torque on joints 1-4 (full torque bar)
K_GAINS = np.array([100.0, 100.0, 100.0, 100.0, 40.0, 25.0, 10.0])  # N*m/rad, as fr3_twin_bringup's controllers.yaml
TAU_MAX = np.array([20.0, 20.0, 20.0, 20.0, 8.0, 8.0, 5.0])          # N*m, ditto
LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class HapticLink:
    def __init__(self, node):
        self.node = node
        self.error_pub = node.create_publisher(JointState, f"{NS}/error", 1)
        self.scale_pub = node.create_publisher(Float64, f"{NS}/stiffness_scale", LATCHED)
        node.create_subscription(Float64MultiArray, f"/twin_relay{NS}/status", self._on_status, 1)  # via twin_relay
        self.scale = 1.0
        self.error: np.ndarray | None = None   # last error sent
        self.sent = 0
        self.status: dict | None = None
        self.status_time = 0.0
        self.set_scale(1.0)

    def _on_status(self, msg: Float64MultiArray) -> None:
        d = list(msg.data) + [0.0] * 6
        self.status = {"gain": d[0], "scale": d[1], "fresh": d[2] > 0.5, "max_error": d[3], "max_tau": d[4],
                       "guard": d[5] > 0.5}
        self.status_time = time.monotonic()

    def controller_alive(self) -> bool:
        return self.status is not None and time.monotonic() - self.status_time < 1.0

    def set_scale(self, scale: float) -> None:
        self.scale = float(np.clip(scale, 0.0, 4.0))
        self.scale_pub.publish(Float64(data=self.scale))

    def send(self, error: np.ndarray) -> None:
        self.error = error
        msg = JointState(name=list(ARM_JOINTS), position=[float(v) for v in error])
        msg.header.stamp = self.node.get_clock().now().to_msg()
        self.error_pub.publish(msg)
        self.sent += 1

    def spring_torque(self) -> float:
        """The controller's spring torque for the last error sent (largest joint, N*m): what the robot
        pushes back with, without the damping that also acts in free motion. 0 without controller status."""
        if self.error is None or not self.controller_alive():
            return 0.0
        e = np.sign(self.error) * np.maximum(np.abs(self.error) - DEADBAND, 0.0)
        tau = np.clip(self.status["gain"] * K_GAINS * e, -TAU_MAX, TAU_MAX)  # gain ramps to the stiffness scale
        return float(np.max(np.abs(tau)))

    def contact(self) -> float:
        """How far past the deadband the real arm is into an object (rad, largest joint)."""
        if self.error is None:
            return 0.0
        return max(0.0, float(np.max(np.abs(self.error))) - DEADBAND)

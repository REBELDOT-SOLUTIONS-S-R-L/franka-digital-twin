"""twin_relay: what the twin needs from the robot, republished under /twin_relay at modest rates.

The twin runs on another machine, usually over Wi-Fi. When the Wi-Fi stalls, sending to it
blocks the publishing thread (synchronous FastDDS writes; measured: up to 1.6 s), and every local
subscriber of that topic starves with it. For /franka/joint_states that is the commander, which
then faults ("robot joint states stopped arriving"). So nothing on the workstation subscribes to
the driver's topics directly: this node does, locally, and only its own sends wait on the Wi-Fi.

  /franka/joint_states                                   -> /twin_relay/franka/joint_states (100 Hz)
  /franka_gripper/joint_states                           -> /twin_relay/franka_gripper/joint_states
  /franka_robot_state_broadcaster/{external_joint_torques, measured_joint_states,
                                   external_wrench_in_base_frame}  -> /twin_relay/... (50 Hz)
  /fr3_haptic_controller/status                          -> /twin_relay/fr3_haptic_controller/status
"""

from __future__ import annotations

import time

import rclpy
from geometry_msgs.msg import WrenchStamped
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

PREFIX = "/twin_relay"
BROADCASTER = "/franka_robot_state_broadcaster"
TOPICS = [  # (topic, type, max rate Hz)
    ("/franka/joint_states", JointState, 100.0),
    ("/franka_gripper/joint_states", JointState, 50.0),
    (f"{BROADCASTER}/external_joint_torques", JointState, 50.0),
    (f"{BROADCASTER}/measured_joint_states", JointState, 50.0),
    (f"{BROADCASTER}/external_wrench_in_base_frame", WrenchStamped, 50.0),
    ("/fr3_haptic_controller/status", Float64MultiArray, 100.0),
]


class Relay(Node):
    def __init__(self):
        super().__init__("twin_relay")
        out_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        for topic, kind, rate in TOPICS:
            pub = self.create_publisher(kind, PREFIX + topic, out_qos)
            state = {"last": 0.0, "period": 1.0 / rate, "pub": pub}
            self.create_subscription(kind, topic, lambda msg, s=state: self._forward(s, msg), qos_profile_sensor_data)
        self.get_logger().info(f"relaying {len(TOPICS)} topics to {PREFIX}/... for the twin")

    @staticmethod
    def _forward(state, msg):
        now = time.monotonic()
        if now - state["last"] >= state["period"]:
            state["last"] = now
            state["pub"].publish(msg)


def main():
    rclpy.init()
    node = Relay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

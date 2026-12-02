"""fr3_viz: read-only robot data for the Foxglove dashboard.

Merges whichever joint-state source is live into one stream and draws the arm, without
publishing anything the robot stack consumes (all outputs are under /fr3):

  in   /tracking/joint_states   fr3_state_publisher (read-only mode), 100 Hz
       /joint_states            franka_ros2 (commander mode): arm + gripper merged, 30 Hz
                                (messages without the fr3 joints, e.g. other lab robots, are ignored)
  out  /fr3/joint_states   sensor_msgs/JointState   fr3_joint1..7 (+ fingers): position, velocity, effort
       /fr3/tcp_pose       geometry_msgs/PoseStamped  TCP in the base frame
       /fr3/gripper_width  std_msgs/Float64           m
       /fr3/robot          visualization_msgs/MarkerArray  arm meshes (package:// URIs, served by foxglove_bridge)

The arm is drawn as mesh markers in frame "base" from forward kinematics, so it works whether
or not a robot_state_publisher / TF tree exists, and never competes with franka_ros2's /tf.
"""

import os
import tempfile
import time
import xml.etree.ElementTree as ET

import numpy as np
import rclpy
from geometry_msgs.msg import Point, Pose, PoseStamped, Quaternion, Vector3
from rclpy.node import Node
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import JointState
from std_msgs.msg import ColorRGBA, Float64
from visualization_msgs.msg import Marker, MarkerArray

from fr3_twin_commander.kinematics import ARM_JOINTS, FINGER_JOINT, TCP_LINK, FR3Model, _transform

FINGERS = ["fr3_finger_joint1", "fr3_finger_joint2"]


def _quat(r: np.ndarray) -> Quaternion:
    w = np.sqrt(max(0.0, 1.0 + r[0, 0] + r[1, 1] + r[2, 2])) / 2
    x = np.sqrt(max(0.0, 1.0 + r[0, 0] - r[1, 1] - r[2, 2])) / 2
    y = np.sqrt(max(0.0, 1.0 - r[0, 0] + r[1, 1] - r[2, 2])) / 2
    z = np.sqrt(max(0.0, 1.0 - r[0, 0] - r[1, 1] + r[2, 2])) / 2
    x = np.copysign(x, r[2, 1] - r[1, 2])
    y = np.copysign(y, r[0, 2] - r[2, 0])
    z = np.copysign(z, r[1, 0] - r[0, 1])
    return Quaternion(x=float(x), y=float(y), z=float(z), w=float(w))


def _pose(t: np.ndarray) -> Pose:
    return Pose(position=Point(x=float(t[0, 3]), y=float(t[1, 3]), z=float(t[2, 3])), orientation=_quat(t[:3, :3]))


def _visuals(urdf: str) -> list[tuple[str, np.ndarray, str, list]]:
    """(link, link_T_visual, mesh uri, scale) for every mesh visual in the URDF."""
    out = []
    for link in ET.fromstring(urdf).findall("link"):
        for vis in link.findall("visual"):
            mesh = vis.find("geometry/mesh")
            if mesh is None:
                continue
            origin = vis.find("origin")
            xyz = [float(v) for v in (origin.get("xyz", "0 0 0") if origin is not None else "0 0 0").split()]
            rpy = [float(v) for v in (origin.get("rpy", "0 0 0") if origin is not None else "0 0 0").split()]
            scale = [float(v) for v in mesh.get("scale", "1 1 1").split()]
            out.append((link.get("name"), _transform(xyz, rpy), mesh.get("filename"), scale))
    return out


class Fr3Viz(Node):
    def __init__(self):
        super().__init__("fr3_viz")
        description = self.declare_parameter("robot_description", "").value
        topics = self.declare_parameter(
            # Not /franka/joint_states: at 1 kHz it costs a Python node about half a CPU core on the robot PC.
            "joint_state_topics", ["/tracking/joint_states", "/joint_states"]).value
        rate = self.declare_parameter("rate", 100.0).value  # max; actual = source rate (30-100 Hz)
        mesh_rate = self.declare_parameter("mesh_rate", 20.0).value
        self.timeout = self.declare_parameter("timeout", 0.5).value
        if not description:
            raise RuntimeError("robot_description parameter is empty (start through fr3_foxglove's launch file)")
        with tempfile.NamedTemporaryFile("w", suffix=".urdf", delete=False) as f:
            f.write(description)
        self.model = FR3Model.from_urdf(f.name, load_collision=False)
        os.unlink(f.name)
        self.visuals = _visuals(description)

        self.q = self.dq = self.tau = None
        self.q_time = 0.0
        self.finger = None
        self.finger_time = 0.0
        # /franka/joint_states arrives at 1 kHz: keep only the newest raw (undecoded) message per
        # topic and decode it at the publish rate, instead of decoding 1000 messages/s in Python.
        self.raw: dict[str, tuple[float, bytes]] = {}
        for topic in topics:
            self.create_subscription(JointState, topic, lambda data, t=topic: self.raw.__setitem__(t, (time.monotonic(), data)),
                                     1, raw=True)
        self.js_pub = self.create_publisher(JointState, "/fr3/joint_states", 10)
        self.tcp_pub = self.create_publisher(PoseStamped, "/fr3/tcp_pose", 10)
        self.width_pub = self.create_publisher(Float64, "/fr3/gripper_width", 10)
        self.mesh_pub = self.create_publisher(MarkerArray, "/fr3/robot", 1)
        self.create_timer(1.0 / rate, self._publish_state)
        self.create_timer(1.0 / mesh_rate, self._publish_meshes)
        self.get_logger().info(f"fr3_viz: {len(self.visuals)} mesh visuals; joint states from {topics}")

    def _decode_latest(self) -> bool:
        """Decode the newest message per topic; True if new arm joints arrived."""
        raw, self.raw = self.raw, {}
        before = self.q_time
        for received, data in raw.values():
            self._on_joints(deserialize_message(data, JointState), received)
        return self.q_time != before

    def _on_joints(self, msg: JointState, now: float) -> None:
        idx = {n: i for i, n in enumerate(msg.name)}
        if all(j in idx for j in ARM_JOINTS):
            k = [idx[j] for j in ARM_JOINTS]
            self.q = np.array([msg.position[i] for i in k])
            self.dq = np.array([msg.velocity[i] for i in k]) if len(msg.velocity) == len(msg.name) else np.zeros(7)
            self.tau = np.array([msg.effort[i] for i in k]) if len(msg.effort) == len(msg.name) else None
            self.q_time = now
        if FINGER_JOINT in idx:
            self.finger = float(msg.position[idx[FINGER_JOINT]])
            self.finger_time = now

    def _fresh(self) -> tuple[bool, bool]:
        now = time.monotonic()
        return (self.q is not None and now - self.q_time < self.timeout,
                self.finger is not None and now - self.finger_time < 2.0)

    def _publish_state(self) -> None:
        new = self._decode_latest()
        arm, finger = self._fresh()
        if not (arm and new):  # publish each robot sample once (no repeats in the plots)
            return
        stamp = self.get_clock().now().to_msg()
        # Build plain lists first: rclpy turns the message's array fields into array.array.
        name, pos, vel = list(ARM_JOINTS), self.q.tolist(), self.dq.tolist()
        eff = self.tau.tolist() if self.tau is not None else []
        if finger:
            name += FINGERS
            pos += [self.finger, self.finger]
            vel += [0.0, 0.0]
            eff += [0.0, 0.0] if eff else []
            self.width_pub.publish(Float64(data=2.0 * self.finger))
        msg = JointState(name=name, position=pos, velocity=vel, effort=eff)
        msg.header.stamp = stamp
        self.js_pub.publish(msg)
        tcp = PoseStamped(pose=_pose(self.model.fk(self.q, self.finger if finger else 0.04)[TCP_LINK]))
        tcp.header.stamp, tcp.header.frame_id = stamp, "base"
        self.tcp_pub.publish(tcp)

    def _publish_meshes(self) -> None:
        arm, finger = self._fresh()
        if not arm:
            return
        poses = self.model.fk(self.q, self.finger if finger else 0.04)
        stamp = self.get_clock().now().to_msg()
        out = MarkerArray()
        for i, (link, link_T_vis, uri, scale) in enumerate(self.visuals):
            if link not in poses:
                continue
            m = Marker(type=Marker.MESH_RESOURCE, action=Marker.ADD, ns="fr3", id=i, mesh_resource=uri,
                       mesh_use_embedded_materials=True, pose=_pose(poses[link] @ link_T_vis),
                       scale=Vector3(x=scale[0], y=scale[1], z=scale[2]), color=ColorRGBA(r=0.9, g=0.9, b=0.9, a=1.0))
            m.header.stamp, m.header.frame_id = stamp, "base"
            out.markers.append(m)
        self.mesh_pub.publish(out)


def main():
    rclpy.init()
    node = Fr3Viz()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

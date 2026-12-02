"""The cameras' hand-eye calibrations (telekinesis-fr3) as static TF.

    wrist webcam (eye in hand):  fr3_link8 -> wrist_camera_optical_frame   (flange_T_camera)
    RealSense (fixed, tripod):   fr3_link0 -> realsense_link               (base_T_camera)

The RealSense calibration gives the pose of the color OPTICAL frame, but the realsense2_camera
driver already publishes realsense_link -> realsense_color_optical_frame (factory extrinsics),
and a frame can only have one parent. So this node waits for that transform and publishes the
base -> realsense_link pose that puts the color optical frame exactly where it was calibrated;
depth and the other optical frames then follow from the factory extrinsics.

Both yaml files are re-read at start only: restart after recalibrating.
"""

from __future__ import annotations

import pathlib

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformListener


def quaternion(R: np.ndarray) -> tuple[float, float, float, float]:
    """(x, y, z, w) of the rotation closest to R."""
    u, _, vt = np.linalg.svd(R)
    R = u @ vt
    # Shepperd: divide by the largest of 4w^2, 4x^2, 4y^2, 4z^2 (stable for any angle)
    d = [R[0, 0] + R[1, 1] + R[2, 2], R[0, 0], R[1, 1], R[2, 2]]
    i = int(np.argmax(d))
    if i == 0:
        s = 2 * np.sqrt(1 + d[0])
        q = [(R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, s / 4]
    elif i == 1:
        s = 2 * np.sqrt(1 + R[0, 0] - R[1, 1] - R[2, 2])
        q = [s / 4, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s, (R[2, 1] - R[1, 2]) / s]
    elif i == 2:
        s = 2 * np.sqrt(1 + R[1, 1] - R[0, 0] - R[2, 2])
        q = [(R[0, 1] + R[1, 0]) / s, s / 4, (R[1, 2] + R[2, 1]) / s, (R[0, 2] - R[2, 0]) / s]
    else:
        s = 2 * np.sqrt(1 + R[2, 2] - R[0, 0] - R[1, 1])
        q = [(R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, s / 4, (R[1, 0] - R[0, 1]) / s]
    q = np.asarray(q)
    return tuple(float(v) for v in q / np.linalg.norm(q))


def matrix(msg: TransformStamped) -> np.ndarray:
    t, r = msg.transform.translation, msg.transform.rotation
    x, y, z, w = r.x, r.y, r.z, r.w
    T = np.eye(4)
    T[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    T[:3, 3] = [t.x, t.y, t.z]
    return T


class CameraTf(Node):
    def __init__(self):
        super().__init__("camera_tf")
        p = self.declare_parameter
        wrist_yaml = p("wrist_calibration", "").value if p("wrist", True).value else ""
        realsense_yaml = p("realsense_calibration", "").value if p("realsense", True).value else ""
        self.base_frame = p("base_frame", "fr3_link0").value
        self.wrist_frame = p("wrist_frame", "wrist_camera_optical_frame").value
        self.rs_link = p("realsense_link", "realsense_link").value
        self.rs_optical = p("realsense_color_optical_frame", "realsense_color_optical_frame").value

        self.broadcaster = StaticTransformBroadcaster(self)
        self.transforms: dict[str, TransformStamped] = {}

        wrist = self._load(wrist_yaml, "flange_T_camera")
        if wrist is not None:
            data, T = wrist
            self._set(data.get("flange_frame", "fr3_link8"), self.wrist_frame, T)

        self.base_T_rs = None
        rs = self._load(realsense_yaml, "base_T_camera")
        if rs is not None:
            self.base_T_rs = rs[1]
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
            self.waited = 0
            self.timer = self.create_timer(1.0, self._realsense)
        self._publish()

    def _load(self, path: str, key: str):
        if not path:
            return None
        try:
            data = yaml.safe_load(pathlib.Path(path).expanduser().read_text())
            T = np.asarray(data[key], float)
        except (OSError, KeyError, TypeError, ValueError) as e:
            self.get_logger().error(f"Cannot read {key} from {path}: {e}")
            return None
        self.get_logger().info(f"{key} from {path} (calibrated {data.get('date', '?')})")
        return data, T

    def _set(self, parent: str, child: str, T: np.ndarray):
        msg = TransformStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id, msg.child_frame_id = parent, child
        msg.transform.translation.x, msg.transform.translation.y, msg.transform.translation.z = map(float, T[:3, 3])
        r = quaternion(T[:3, :3])
        msg.transform.rotation.x, msg.transform.rotation.y, msg.transform.rotation.z, msg.transform.rotation.w = r
        self.transforms[child] = msg

    def _publish(self):
        # The Python broadcaster does not accumulate: every message must carry all our transforms.
        if self.transforms:
            self.broadcaster.sendTransform(list(self.transforms.values()))

    def _realsense(self):
        try:
            link_T_optical = matrix(self.tf_buffer.lookup_transform(self.rs_link, self.rs_optical, Time()))
        except Exception:  # noqa: BLE001 - tf2 raises several types; all mean "not there yet"
            self.waited += 1
            if self.waited in (5, 30):
                self.get_logger().warn(f"Still waiting for {self.rs_link} -> {self.rs_optical} from the "
                                       "RealSense driver.")
            return
        self.timer.cancel()
        self._set(self.base_frame, self.rs_link, self.base_T_rs @ np.linalg.inv(link_T_optical))
        self._publish()
        self.get_logger().info(f"Published {self.base_frame} -> {self.rs_link} (RealSense calibration).")


def main():
    rclpy.init()
    node = CameraTf()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

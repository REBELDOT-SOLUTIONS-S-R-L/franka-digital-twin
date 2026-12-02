"""USB webcam (the FR3 wrist camera) on ROS 2.

    ros2 run fr3_cameras webcam --ros-args -r __node:=wrist_camera -p device:=/dev/v4l/by-id/...

Publishes, relative to the node name (e.g. /wrist_camera/...):
    image_raw/compressed  sensor_msgs/CompressedImage  the camera's own JPEG frames, passed through
                                                       untouched (cheap to publish, ~200 KB at 720p)
    image_raw             sensor_msgs/Image (bgr8)     decoded, only while someone subscribes
    camera_info           sensor_msgs/CameraInfo       from the telekinesis-fr3 calibration yaml

The image topics use the sensor-data QoS (best effort, keep last 1): a slow or remote viewer
drops frames instead of making the camera queue and resend them over Wi-Fi.
"""

from __future__ import annotations

import pathlib
import threading
import time

import cv2
import numpy as np
import rclpy
import yaml
from rclpy.node import Node
from rclpy.qos import QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage, Image


class Webcam(Node):
    def __init__(self):
        super().__init__("webcam")
        p = self.declare_parameter
        self.device = p("device", "/dev/v4l/by-id/usb-170428-_Integrated_Webcam_HD-video-index0").value
        self.width = p("width", 1280).value
        self.height = p("height", 720).value
        self.fps = p("fps", 30.0).value
        self.frame_id = p("frame_id", "wrist_camera_optical_frame").value
        calibration = p("calibration", "").value

        self.pub_jpeg = self.create_publisher(CompressedImage, "~/image_raw/compressed", qos_profile_sensor_data)
        self.pub_raw = self.create_publisher(Image, "~/image_raw", qos_profile_sensor_data)
        # camera_info is reliable + latched-ish (depth 1), so late joiners and default-QoS tools get it.
        self.pub_info = self.create_publisher(CameraInfo, "~/camera_info", QoSProfile(depth=1))
        self.info = self._load_info(calibration)

        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _load_info(self, path: str) -> CameraInfo | None:
        if not path:
            self.get_logger().warn("No calibration given: camera_info is not published.")
            return None
        try:
            data = yaml.safe_load(pathlib.Path(path).expanduser().read_text())
        except OSError as e:
            self.get_logger().warn(f"Calibration {path} not readable ({e}): camera_info is not published.")
            return None
        w, h = data.get("image_size", [self.width, self.height])
        if (w, h) != (self.width, self.height):
            self.get_logger().warn(f"Calibration is for {w}x{h}, the camera runs at {self.width}x{self.height}: "
                                   "camera_info is not published.")
            return None
        K = np.asarray(data["K"], float)
        info = CameraInfo(width=int(w), height=int(h), distortion_model="plumb_bob")
        info.header.frame_id = self.frame_id
        info.k = K.ravel().tolist()
        info.d = [float(x) for x in data.get("dist", [0.0] * 5)]
        info.r = np.eye(3).ravel().tolist()
        info.p = np.hstack([K, np.zeros((3, 1))]).ravel().tolist()
        self.get_logger().info(f"camera_info from {path} (calibrated {data.get('date', '?')})")
        return info

    def _open(self):
        cap = cv2.VideoCapture(self.device, cv2.CAP_V4L2)
        if not cap.isOpened():
            return None
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))  # USB 2: raw 720p is too much bandwidth
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        cap.set(cv2.CAP_PROP_FPS, self.fps)
        # No CAP_PROP_BUFFERSIZE=1: with a single V4L2 buffer the camera skips every other frame
        # (30 -> 15 fps). Reading continuously keeps the default queue empty, so latency stays low.
        cap.set(cv2.CAP_PROP_AUTOFOCUS, 0)       # refocusing would change the calibrated focal length
        cap.set(cv2.CAP_PROP_CONVERT_RGB, 0)     # hand over the JPEG bytes as they come from the camera
        return cap

    def _run(self):
        warned = False
        while not self._stop.is_set() and rclpy.ok():
            cap = self._open()
            if cap is None:
                if not warned:
                    self.get_logger().error(f"Cannot open {self.device} (unplugged, or another program "
                                            "is using it?). Retrying every 2 s.")
                    warned = True
                self._stop.wait(2.0)
                continue
            warned = False
            self.get_logger().info(f"Streaming {self.device} at {self.width}x{self.height}, {self.fps:g} fps")
            try:
                self._stream(cap)
            except Exception as e:  # noqa: BLE001 - e.g. publishing after Ctrl-C shut the context down
                if rclpy.ok() and not self._stop.is_set():
                    self.get_logger().error(f"Streaming failed: {e}")
                else:
                    return
            finally:
                cap.release()
            if not self._stop.is_set() and rclpy.ok():
                self.get_logger().error("The webcam stopped giving frames; reopening.")
                self._stop.wait(1.0)

    def _stream(self, cap):
        failures = 0
        while not self._stop.is_set() and rclpy.ok():
            ok, buf = cap.read()
            stamp = self.get_clock().now().to_msg()
            if not ok or buf is None or buf.size == 0:
                failures += 1
                if failures > 10:
                    return
                time.sleep(0.05)
                continue
            failures = 0
            jpeg = buf.tobytes()
            if jpeg[:2] != b"\xff\xd8":  # the driver decoded after all: encode it ourselves
                frame = buf if buf.ndim == 3 else None
                if frame is None:
                    continue
                jpeg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 90])[1].tobytes()
            msg = CompressedImage(format="jpeg", data=jpeg)
            msg.header.stamp, msg.header.frame_id = stamp, self.frame_id
            self.pub_jpeg.publish(msg)
            if self.pub_raw.get_subscription_count() > 0:
                frame = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
                if frame is not None:
                    img = Image(height=frame.shape[0], width=frame.shape[1], encoding="bgr8",
                                step=frame.shape[1] * 3, data=frame.tobytes())
                    img.header = msg.header
                    self.pub_raw.publish(img)
            if self.info is not None:
                self.info.header.stamp = stamp
                self.pub_info.publish(self.info)

    def destroy_node(self):
        self._stop.set()
        self._thread.join(timeout=2.0)
        super().destroy_node()


def main():
    rclpy.init()
    node = Webcam()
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

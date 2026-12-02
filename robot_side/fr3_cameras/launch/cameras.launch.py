"""FR3 cameras on ROS 2: wrist webcam + RealSense D435, with their calibrations as TF.

    ros2 launch fr3_cameras cameras.launch.py                 # both cameras
    ros2 launch fr3_cameras cameras.launch.py realsense:=false
    ros2 launch fr3_cameras cameras.launch.py pointcloud:=true

Topics (see README.md):
    /wrist_camera/image_raw[/compressed], /wrist_camera/camera_info
    /realsense/color/image_raw[/compressed], /realsense/color/camera_info
    /realsense/aligned_depth_to_color/image_raw[/compressedDepth], .../camera_info
    /realsense/depth/color/points                                (pointcloud:=true)
TF: fr3_link8 -> wrist_camera_optical_frame, fr3_link0 -> realsense_link -> realsense_*_frame

The cameras are opened exclusively: while this runs, telekinesis-fr3 cannot open them (and the
other way round). The nodes run niced so they never compete with the robot's control loop.
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

CALIBRATION_DIR = os.path.expanduser("~/workspace/telekinesis-fr3/fr3/scripts")
WRIST_DEVICE = "/dev/v4l/by-id/usb-170428-_Integrated_Webcam_HD-video-index0"
REALSENSE_SERIAL = "147122078084"
NICE = "nice -n 10"


def generate_launch_description():
    arg = LaunchConfiguration
    calib = arg("calibration_dir")
    rs_fps = arg("realsense_fps")
    return LaunchDescription([
        DeclareLaunchArgument("wrist", default_value="true", description="start the wrist webcam"),
        DeclareLaunchArgument("realsense", default_value="true", description="start the RealSense D435"),
        DeclareLaunchArgument("pointcloud", default_value="false", description="RealSense colored point cloud"),
        DeclareLaunchArgument("calibration_dir", default_value=CALIBRATION_DIR,
                              description="telekinesis-fr3 calibration yaml files"),
        DeclareLaunchArgument("wrist_device", default_value=WRIST_DEVICE),
        DeclareLaunchArgument("wrist_fps", default_value="30.0"),
        DeclareLaunchArgument("realsense_serial", default_value=REALSENSE_SERIAL),
        DeclareLaunchArgument("realsense_fps", default_value="30",
                              description="6, 15 or 30 (color and depth, 640x480: the calibrated size)"),

        Node(
            package="fr3_cameras", executable="webcam", name="wrist_camera", output="screen", prefix=NICE,
            condition=IfCondition(arg("wrist")),
            parameters=[{
                "device": arg("wrist_device"),
                "width": 1280, "height": 720,  # the calibrated size
                "fps": ParameterValue(arg("wrist_fps"), value_type=float),
                "frame_id": "wrist_camera_optical_frame",
                "calibration": PathJoinSubstitution([calib, "wrist_camera_extrinsics.yaml"]),
            }],
        ),
        Node(
            package="realsense2_camera", executable="realsense2_camera_node", name="realsense", namespace="",
            output="screen", prefix=NICE, condition=IfCondition(arg("realsense")),
            parameters=[{
                "camera_name": "realsense",
                "serial_no": ParameterValue(arg("realsense_serial"), value_type=str),
                "enable_color": True, "enable_depth": True,
                "enable_infra1": False, "enable_infra2": False, "enable_gyro": False, "enable_accel": False,
                "rgb_camera.color_profile": ["640,480,", rs_fps],
                "depth_module.depth_profile": ["640,480,", rs_fps],
                "align_depth.enable": True,
                "pointcloud.enable": ParameterValue(arg("pointcloud"), value_type=bool),
                "publish_tf": True, "tf_publish_rate": 0.0,
                # best effort, keep last: slow or remote (Wi-Fi) viewers drop frames instead of
                # making the driver resend them. camera_info topics stay reliable.
                "color_qos": "SENSOR_DATA", "depth_qos": "SENSOR_DATA", "pointcloud.pointcloud_qos": "SENSOR_DATA",
            }],
        ),
        Node(
            package="fr3_cameras", executable="camera_tf", name="camera_tf", output="screen",
            parameters=[{
                "wrist": ParameterValue(arg("wrist"), value_type=bool),
                "realsense": ParameterValue(arg("realsense"), value_type=bool),
                "wrist_calibration": PathJoinSubstitution([calib, "wrist_camera_extrinsics.yaml"]),
                "realsense_calibration": PathJoinSubstitution([calib, "camera_extrinsics.yaml"]),
                "base_frame": "fr3_link0",
            }],
        ),
    ])

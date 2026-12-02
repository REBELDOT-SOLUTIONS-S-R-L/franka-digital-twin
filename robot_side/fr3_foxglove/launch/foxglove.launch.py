"""Foxglove dashboard backend for the FR3 (read-only).

    ros2 launch fr3_foxglove foxglove.launch.py        # then connect Foxglove to ws://<robot-pc>:8765

Starts fr3_viz (merged joint states, TCP pose, arm meshes under /fr3) and foxglove_bridge.
The bridge is READ-ONLY: Foxglove clients cannot publish, call services or set parameters, so
the dashboard can never command the robot (the controller's own topics stay out of reach).
Works with either source on the robot laptop: fr3_state_publisher or franka_ros2.
"""

import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

TOPICS = [
    "^/fr3/.*",                         # this package: merged joint states, TCP, gripper, meshes
    "^/tf$", "^/tf_static$", "^/robot_description$",
    "^/twin_commander/(status|plan)$",  # commander status and accepted plan
    # franka_ros2 extras with standard types (external torques, wrench, poses); robot_state needs
    # franka_msgs, which this workspace does not provide.
    "^/franka_robot_state_broadcaster/(?!robot_state$).*",
    "^/isaac/joint_states$",            # the twin, for comparison
]


def generate_launch_description():
    xacro_file = os.path.join(get_package_share_directory("franka_description"), "robots", "fr3", "fr3.urdf.xacro")
    description = xacro.process_file(xacro_file, mappings={"hand": "true", "ee_id": "franka_hand"}).toxml()
    return LaunchDescription([
        DeclareLaunchArgument("port", default_value="8765"),
        DeclareLaunchArgument("rate", default_value="100.0", description="max /fr3/joint_states rate (Hz)"),
        Node(
            package="fr3_foxglove", executable="fr3_viz", name="fr3_viz", output="screen",
            parameters=[{"robot_description": description,
                         "rate": ParameterValue(LaunchConfiguration("rate"), value_type=float)}],
        ),
        Node(
            package="foxglove_bridge", executable="foxglove_bridge", name="fr3_foxglove_bridge", output="screen",
            parameters=[{
                "port": ParameterValue(LaunchConfiguration("port"), value_type=int),
                "address": "0.0.0.0",
                "topic_whitelist": TOPICS,
                # Read-only: no clientPublish / services / parameters capabilities.
                "capabilities": ["connectionGraph", "assets"],
                "service_whitelist": ["^$"],
                "param_whitelist": ["^$"],
                "client_topic_whitelist": ["^$"],
            }],
        ),
    ])

"""ros2 launch fr3_twin_commander commander.launch.py [dry_run:=true|false]

dry_run defaults to true: the commander plans and validates but cannot move the robot.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    params = os.path.join(get_package_share_directory("fr3_twin_commander"), "config", "commander.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("dry_run", default_value="true",
                              description="true: plan and validate only, never command the robot"),
        Node(
            package="fr3_twin_commander",
            executable="commander",
            name="twin_commander",
            parameters=[params, {"dry_run": ParameterValue(LaunchConfiguration("dry_run"), value_type=bool)}],
            output="screen",
            # Its status and plans go to the twin over Wi-Fi: send them from a separate thread, so a
            # Wi-Fi stall cannot block the executor that watches the robot's joint states.
            additional_env={"RMW_FASTRTPS_PUBLICATION_MODE": "ASYNCHRONOUS"},
        ),
    ])

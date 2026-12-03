"""Robot-side stack for the Isaac Sim digital twin: one launch, one FCI connection.

  ros2 launch fr3_twin_bringup twin.launch.py [mode:=idle|twin|freedrive|haptic] [dry_run:=true|false]
      robot_ip:=<FCI address> [use_fake_hardware:=false] [foxglove:=false] [cameras:=false]

Starts franka_ros2's driver (ros2_control_node + FrankaHardwareInterface), the gripper,
the joint-state and robot-state broadcasters, robot_state_publisher, joint_state_publisher
(arm + gripper on /joint_states), fr3_twin_commander and twin_relay (the driver's topics for the
twin, so a Wi-Fi stall cannot block the driver's publishers). MoveIt and RViz are not started.

Every arm controller is loaded; only the one for `mode` is activated. Change the mode later
with the commander (`fr3twin mode ...` or the twin's panel), which switches controllers
without restarting the driver. Usually started through the `fr3twin` script, which checks
first that nothing else holds FCI.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, Shutdown
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# Mode -> arm controller; keep in line with fr3_twin_commander's config/commander.yaml.
MODES = {
    "idle": None,
    "twin": "fr3_arm_controller",
    "freedrive": "gravity_compensation_example_controller",
    "haptic": "fr3_haptic_controller",
}


def _launch(name, package, file, **args):
    path = os.path.join(get_package_share_directory(package), "launch", file)
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path), launch_arguments=args.items(),
                                    condition=IfCondition(LaunchConfiguration(name)) if name else None)


def _setup(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    mode, robot_ip, fake = arg("mode"), arg("robot_ip"), arg("use_fake_hardware").lower() == "true"
    mode = {"follow": "twin"}.get(mode, mode)  # earlier name
    if mode not in MODES:
        raise RuntimeError(f"mode:={mode} is not one of {list(MODES)}")
    if not fake and not robot_ip:
        raise RuntimeError("robot_ip:=<FCI address> is required (or use_fake_hardware:=true)")

    xacro = os.path.join(get_package_share_directory("franka_bringup"), "urdf", "franka_arm.urdf.xacro")
    description = {"robot_description": ParameterValue(Command([
        FindExecutable(name="xacro"), " ", xacro, " robot_type:=fr3 hand:=", arg("load_gripper"),
        " ee_id:=franka_hand robot_ip:=", robot_ip, " use_fake_hardware:=", str(fake).lower(),
        " fake_sensor_commands:=false"]), value_type=str)}
    controllers = os.path.join(get_package_share_directory("fr3_twin_bringup"), "config", "controllers.yaml")

    def spawner(names, *extra):
        return Node(package="controller_manager", executable="spawner", output="screen",
                    arguments=[*names, "--controller-manager", "/controller_manager",
                               "--controller-manager-timeout", "60", *extra])

    active = ["joint_state_broadcaster"] + ([] if fake else ["franka_robot_state_broadcaster"])
    if MODES[mode]:
        active.append(MODES[mode])
    inactive = [c for c in MODES.values() if c and c != MODES[mode]]

    nodes = [
        Node(package="robot_state_publisher", executable="robot_state_publisher", output="both",
             parameters=[description]),
        Node(package="controller_manager", executable="ros2_control_node", output="screen",
             parameters=[description, controllers],
             remappings=[("joint_states", "franka/joint_states")],
             on_exit=Shutdown(reason="ros2_control_node exited")),
        spawner(active),
        spawner(inactive, "--inactive"),
        Node(package="joint_state_publisher", executable="joint_state_publisher",
             parameters=[{"source_list": ["franka/joint_states", "franka_gripper/joint_states"], "rate": 30}]),
        _launch("load_gripper", "franka_gripper", "gripper.launch.py", robot_ip=robot_ip,
                use_fake_hardware=str(fake).lower(), namespace=""),
        _launch(None, "fr3_twin_commander", "commander.launch.py", dry_run=arg("dry_run")),
        Node(package="fr3_twin_commander", executable="relay", output="both"),
        _launch("foxglove", "fr3_foxglove", "foxglove.launch.py"),
        _launch("cameras", "fr3_cameras", "cameras.launch.py"),
    ]
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="idle", description=f"initial mode: {', '.join(MODES)}"),
        DeclareLaunchArgument("dry_run", default_value="true",
                              description="commander dry run: plans and checks, never sends motions"),
        DeclareLaunchArgument("robot_ip", default_value="", description="FCI address of the FR3 (required unless fake)"),
        DeclareLaunchArgument("use_fake_hardware", default_value="false",
                              description="ros2_control mock hardware instead of the robot (no FCI)"),
        DeclareLaunchArgument("load_gripper", default_value="true"),
        DeclareLaunchArgument("foxglove", default_value="false", description="also start fr3_foxglove"),
        DeclareLaunchArgument("cameras", default_value="false", description="also start fr3_cameras"),
        OpaqueFunction(function=_setup),
    ])

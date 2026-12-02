"""Print `export ...` lines that configure ROS 2 for Isaac Sim's bundled Jazzy libraries.

Usage (from run.sh):  eval "$(python -m twin.ros_env [--rclpy])"

Isaac Sim 5.1 runs on Python 3.11; the host's /opt/ros/jazzy is built for Python 3.12,
so the twin never sources it. Instead it uses the Jazzy libraries shipped inside the
isaacsim.ros2.bridge extension, with the same RMW / domain / discovery settings as
the real robot stack (config/twin.yaml -> ros2). Values already present in the
environment (ROS_DOMAIN_ID, RMW_IMPLEMENTATION, ROS_AUTOMATIC_DISCOVERY_RANGE) win.
"""

import argparse
import importlib.util
import os
import shlex

from twin.config import load_config


def bridge_dir() -> str:
    spec = importlib.util.find_spec("isaacsim")
    root = list(spec.submodule_search_locations)[0]
    return os.path.join(root, "exts", "isaacsim.ros2.bridge")


def _strip(paths: str, needle: str) -> str:
    return os.pathsep.join(p for p in paths.split(os.pathsep) if p and needle not in p)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--rclpy", action="store_true", help="also expose the bundled rclpy (for standalone tools)")
    args = parser.parse_args()

    ros = load_config()["ros2"]
    distro = ros["distro"]
    lib = os.path.join(bridge_dir(), distro, "lib")
    env = {
        "ROS_DISTRO": distro,
        "RMW_IMPLEMENTATION": os.environ.get("RMW_IMPLEMENTATION") or ros["rmw_implementation"],
        "ROS_DOMAIN_ID": os.environ.get("ROS_DOMAIN_ID") or str(ros["domain_id"]),
        "ROS_AUTOMATIC_DISCOVERY_RANGE": os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE")
        or ros["automatic_discovery_range"],
        # Drop any sourced system ROS (Python 3.12) and prepend the bundled libs.
        "LD_LIBRARY_PATH": os.pathsep.join(filter(None, [lib, _strip(os.environ.get("LD_LIBRARY_PATH", ""), "/opt/ros/")])),
        "PYTHONPATH": _strip(os.environ.get("PYTHONPATH", ""), "/opt/ros/"),
    }
    if args.rclpy:
        env["PYTHONPATH"] = os.pathsep.join(filter(None, [os.path.join(bridge_dir(), distro, "rclpy"), env["PYTHONPATH"]]))
    for key, value in env.items():
        print(f"export {key}={shlex.quote(value)}")
    print("unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH ROS_LOCALHOST_ONLY")


if __name__ == "__main__":
    main()

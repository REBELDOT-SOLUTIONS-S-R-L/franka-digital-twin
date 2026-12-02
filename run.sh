#!/usr/bin/env bash
# Franka Research 3 digital twin launcher (Isaac Sim 5.1 + ROS 2 Jazzy bridge).
set -euo pipefail
PROJECT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ISAAC_PYTHON="${ISAACLAB_PYTHON:-${PROJECT_DIR}/../../.venv/bin/python}"
if [[ ! -x "$ISAAC_PYTHON" ]]; then
    echo "Set ISAACLAB_PYTHON to the Python executable of your Isaac Sim / Isaac Lab environment." >&2
    exit 1
fi
export PYTHONUNBUFFERED=1
export PYTHONPATH="$PROJECT_DIR${PYTHONPATH:+:$PYTHONPATH}"
cd "$PROJECT_DIR"

ros_env() { eval "$("$ISAAC_PYTHON" -m twin.ros_env "$@")"; }
need_robot() { [[ -f assets/fr3/fr3.usd ]] || build_robot; }
build_robot() {
    ./scripts/generate_urdf.sh
    "$ISAAC_PYTHON" scripts/build_robot_usd.py
}

MODE="${1:-sim}"
if [[ $# -gt 0 ]]; then shift; fi
case "$MODE" in
    sim)
        need_robot; ros_env
        export PUBLIC_IP="${PUBLIC_IP:-$(ip -4 route get 1.1.1.1 | awk '{for(i=1;i<NF;i++) if($i=="src") print $(i+1)}')}"
        echo "WebRTC: open the Isaac Sim WebRTC Streaming Client and connect to $PUBLIC_IP (TCP 49100, UDP 47998)"
        exec "$ISAAC_PYTHON" scripts/twin_sim.py --livestream 1 "$@" ;;
    gui)         need_robot; ros_env; exec "$ISAAC_PYTHON" scripts/twin_sim.py "$@" ;;
    headless)    need_robot; ros_env; exec "$ISAAC_PYTHON" scripts/twin_sim.py --headless "$@" ;;
    build-robot) build_robot ;;
    ros-check)   ros_env --rclpy; exec "$ISAAC_PYTHON" scripts/ros_check.py "$@" ;;
    ros-env)     "$ISAAC_PYTHON" -m twin.ros_env "$@" ;;
    deploy-robot) exec "$PROJECT_DIR/robot_side/deploy.sh" "$@" ;;
    *) echo "Usage: ./run.sh {sim|gui|headless|build-robot|ros-check|ros-env|deploy-robot} [args]" >&2; exit 2 ;;
esac

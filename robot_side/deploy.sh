#!/usr/bin/env bash
# Copy the robot-side packages to the robot laptop (~/fr3_ws/src) and build them there, then link
# the fr3twin starter script into ~/.local/bin. Builds only these packages; starts nothing.
#
# The build sources franka_ros2_ws: it carries its own ros2_control (newer than /opt/ros/jazzy's),
# and packages that the driver loads (controllers) must be built against that one.
set -euo pipefail
HERE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
HOST="${ROBOT_PC:-rebelfranka@<robot-pc>}"
KEY="${ROBOT_PC_KEY:-$HOME/.ssh/id_ed25519_franka_migration}"
SSH=(ssh -o BatchMode=yes -o IdentitiesOnly=yes -i "$KEY" ${ROBOT_PC_SSH_OPTS:-})

PACKAGES=(fr3_twin_commander fr3_haptic_controller fr3_twin_bringup fr3_foxglove fr3_cameras)
for pkg in "${PACKAGES[@]}"; do
    rsync -a --delete --exclude __pycache__ -e "${SSH[*]}" "$HERE/$pkg/" "$HOST:fr3_ws/src/$pkg/"
done
"${SSH[@]}" "$HOST" bash -s -- "${PACKAGES[@]}" <<'EOF'
set -eo pipefail
set +u
source /opt/ros/jazzy/setup.bash
source ~/workspace/franka_ros2_ws/install/setup.bash
set -u
cd ~/fr3_ws
colcon build --symlink-install --packages-select "$@" --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF 2>&1 | tail -4
mkdir -p ~/.local/bin
ln -sfn ~/fr3_ws/src/fr3_twin_bringup/scripts/fr3twin ~/.local/bin/fr3twin
EOF
echo "Deployed ${PACKAGES[*]} to $HOST:~/fr3_ws/src (fr3twin linked into ~/.local/bin)"

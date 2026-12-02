#!/usr/bin/env bash
# Copy the robot-side packages (fr3_twin_commander, fr3_foxglove, fr3_cameras) to the robot laptop
# (~/fr3_ws/src) and build them there. Builds only these packages; starts nothing.
set -euo pipefail
HERE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
HOST="${ROBOT_PC:-rebelfranka@<robot-pc>}"
KEY="${ROBOT_PC_KEY:-$HOME/.ssh/id_ed25519_franka_migration}"
SSH=(ssh -o BatchMode=yes -o IdentitiesOnly=yes -i "$KEY")

PACKAGES=(fr3_twin_commander fr3_foxglove fr3_cameras)
for pkg in "${PACKAGES[@]}"; do
    rsync -a --delete --exclude __pycache__ -e "${SSH[*]}" "$HERE/$pkg/" "$HOST:fr3_ws/src/$pkg/"
done
"${SSH[@]}" "$HOST" bash -s -- "${PACKAGES[@]}" <<'EOF'
set -e
source /opt/ros/jazzy/setup.bash
cd ~/fr3_ws
colcon build --symlink-install --packages-select "$@" 2>&1 | tail -4
EOF
echo "Deployed ${PACKAGES[*]} to $HOST:~/fr3_ws/src"

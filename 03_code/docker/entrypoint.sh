#!/usr/bin/env bash
set -e

export HOME="${HOME:-/tmp/ros_home}"
mkdir -p "$HOME"

export XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-/tmp/runtime-$(id -u)}"
mkdir -p "$XDG_RUNTIME_DIR"
chmod 700 "$XDG_RUNTIME_DIR" 2>/dev/null || true

source /opt/ros/jazzy/setup.bash
if [ -f /workspace/03_code/ros2_ws/install/setup.bash ]; then
    source /workspace/03_code/ros2_ws/install/setup.bash
fi

exec "$@"

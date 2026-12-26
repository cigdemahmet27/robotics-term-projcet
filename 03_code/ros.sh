#!/usr/bin/env bash
# Runs a command inside ROS 2 Jazzy with our 03_code/ros2_ws workspace sourced.
# Supports (in order):
#   1. Native / Docker ROS 2 Jazzy (/opt/ros/jazzy/setup.bash or $ROS_DISTRO set)
#   2. Course pixi environment (${ROS_PIXI:-$HOME/Desktop/ROS2_Ubuntu}/pixi.toml)
# Usage:
#   ./ros.sh build | test | <any command>
set -e
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PIXI_MANIFEST="${ROS_PIXI:-$HOME/Desktop/ROS2_Ubuntu}/pixi.toml"

run() {
    if [ -f /opt/ros/jazzy/setup.bash ] || [ -n "${ROS_DISTRO:-}" ]; then
        bash -c '
            here="$1"; cwd="$2"; shift 2
            [ -f /opt/ros/jazzy/setup.bash ] && source /opt/ros/jazzy/setup.bash
            [ -f "$here/ros2_ws/install/setup.bash" ] && source "$here/ros2_ws/install/setup.bash"
            cd "$cwd"; exec "$@"' _ "$HERE" "$PWD" "$@"
    elif [ -f "$PIXI_MANIFEST" ]; then
        PIXI="$(command -v pixi || echo "$HOME/.pixi/bin/pixi")"
        "$PIXI" run --frozen --manifest-path "$PIXI_MANIFEST" bash -c '
            here="$1"; cwd="$2"; shift 2
            [ -f "$here/ros2_ws/install/setup.bash" ] && source "$here/ros2_ws/install/setup.bash"
            cd "$cwd"; exec "$@"' _ "$HERE" "$PWD" "$@"
    else
        echo "No ROS 2 Jazzy environment found (/opt/ros/jazzy or $PIXI_MANIFEST)." >&2
        echo "Build and enter the Docker container: ./03_code/docker/build.sh && ./03_code/docker/run.sh" >&2
        exit 1
    fi
}

case "${1:-}" in
build) cd "$HERE/ros2_ws" && run colcon build --symlink-install ;;
test)  cd "$HERE/ros2_ws/src/bump_memory" && run python3 -m pytest -q test ;;
"")    sed -n '2,7p' "$0" ;;
*)     run "$@" ;;
esac

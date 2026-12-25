#!/usr/bin/env bash
# Runs a command inside the course's ROS 2 Jazzy pixi environment with our workspace sourced.
#   ./ros.sh build | test | <any command>
# The pixi project is taken from $ROS_PIXI (default ~/Desktop/ROS2_Ubuntu); it is not modified.
set -e
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PIXI="$(command -v pixi || echo "$HOME/.pixi/bin/pixi")"
run() {
    "$PIXI" run --frozen --manifest-path "${ROS_PIXI:-$HOME/Desktop/ROS2_Ubuntu}/pixi.toml" bash -c '
        here="$1"; cwd="$2"; shift 2
        [ -f "$here/ros2_ws/install/setup.bash" ] && source "$here/ros2_ws/install/setup.bash"
        cd "$cwd"; exec "$@"' _ "$HERE" "$PWD" "$@"
}
case "${1:-}" in
build) cd "$HERE/ros2_ws" && run colcon build --symlink-install ;;
test)  cd "$HERE/ros2_ws/src/bump_memory" && run python -m pytest -q test ;;
"")    sed -n '2,4p' "$0" ;;
*)     run "$@" ;;
esac

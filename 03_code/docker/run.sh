#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"

IMAGE_NAME="${IMAGE_NAME:-air-bumper-ros2:jazzy}"
CONTAINER_NAME="${CONTAINER_NAME:-air-bumper-ros2}"

# Attach another shell to an already-running container: ./run.sh shell
if [ "${1:-}" = "shell" ]; then
    exec docker exec -it "${CONTAINER_NAME}" bash
fi

if [ -n "${DISPLAY:-}" ] && command -v xhost >/dev/null 2>&1; then
    xhost +local:docker >/dev/null 2>&1 || true
fi

TTY_FLAGS=(-i)
if [ -t 0 ] && [ -t 1 ]; then
    TTY_FLAGS=(-it)
fi

DOCKER_ARGS=(
    --rm
    "${TTY_FLAGS[@]}"
    --name "${CONTAINER_NAME}"
    --user "$(id -u):$(id -g)"
    --network host
    --ipc host
    -e "HOME=/tmp/ros_home"
    -e "DISPLAY=${DISPLAY:-:0}"
    -e "QT_X11_NO_MITSHM=1"
    -v /tmp/.X11-unix:/tmp/.X11-unix:rw
    -v "${REPO_ROOT}:/workspace:rw"
)

# NVIDIA GPU: pass only that one. Gazebo crashes at start if the container sees only the Intel GPU
# of such a laptop, or both. NO_NVIDIA=1 ./run.sh skips this.
if [ -z "${NO_NVIDIA:-}" ] && command -v nvidia-smi >/dev/null 2>&1 \
        && [[ "$(docker info --format '{{json .Runtimes}}' 2>/dev/null)" == *nvidia* ]]; then
    DOCKER_ARGS+=(--gpus all -e NVIDIA_DRIVER_CAPABILITIES=all
                  -e __NV_PRIME_RENDER_OFFLOAD=1 -e __GLX_VENDOR_LIBRARY_NAME=nvidia)
# Intel / AMD: DRI device + its host groups so non-root OpenGL works
elif [ -d /dev/dri ]; then
    DOCKER_ARGS+=(--device /dev/dri:/dev/dri)
    for dev in /dev/dri/card* /dev/dri/renderD*; do
        if [ -e "$dev" ]; then
            gid="$(stat -c '%g' "$dev")"
            DOCKER_ARGS+=(--group-add "$gid")
        fi
    done
fi

# Optional software-rendering override: LIBGL_ALWAYS_SOFTWARE=1 ./run.sh
if [ -n "${LIBGL_ALWAYS_SOFTWARE:-}" ]; then
    DOCKER_ARGS+=(-e "LIBGL_ALWAYS_SOFTWARE=${LIBGL_ALWAYS_SOFTWARE}")
fi

exec docker run "${DOCKER_ARGS[@]}" "${IMAGE_NAME}" "$@"

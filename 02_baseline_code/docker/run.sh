#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BASELINE_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"

IMAGE_NAME="${IMAGE_NAME:-air-bumper-baseline:noetic}"
CONTAINER_NAME="${CONTAINER_NAME:-air-bumper-baseline}"

# Open another terminal inside an already-running container: ./run.sh shell
if [ "${1:-}" = "shell" ]; then
    exec docker exec -it "${CONTAINER_NAME}" bash
fi

# Allow local Docker containers to connect to X11 for Gazebo and RViz GUIs
if [ -n "${DISPLAY:-}" ] && command -v xhost >/dev/null 2>&1; then
    xhost +local:docker >/dev/null 2>&1 || true
fi

DOCKER_ARGS=(
    --rm -it
    --name "${CONTAINER_NAME}"
    --network host
    --ipc host
    -e "DISPLAY=${DISPLAY:-:0}"
    -e "QT_X11_NO_MITSHM=1"
    -v /tmp/.X11-unix:/tmp/.X11-unix:rw
    -v "${BASELINE_DIR}:/workspace/02_baseline_code:ro"
)

# Pass Intel / AMD DRI device for hardware-accelerated OpenGL (Gazebo + gpu_ray)
if [ -d /dev/dri ]; then
    DOCKER_ARGS+=(--device /dev/dri:/dev/dri)
fi

# Optional software-rendering override: LIBGL_ALWAYS_SOFTWARE=1 ./run.sh
if [ -n "${LIBGL_ALWAYS_SOFTWARE:-}" ]; then
    DOCKER_ARGS+=(-e "LIBGL_ALWAYS_SOFTWARE=${LIBGL_ALWAYS_SOFTWARE}")
fi

exec docker run "${DOCKER_ARGS[@]}" "${IMAGE_NAME}" "$@"

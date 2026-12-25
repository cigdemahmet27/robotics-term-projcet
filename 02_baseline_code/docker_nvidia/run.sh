#!/bin/bash
# Host-side helper for the Air Bumper container.
#   ./run.sh build     build the image (first time ~30-60 min)
#   ./run.sh up        start the container in the background (GPU + display)
#   ./run.sh shell     open a shell in the running container (use as many as you like)
#   ./run.sh down      stop and remove the container (the catkin build volume is kept)
#   ./run.sh status    show image, container and volume
# Options: NO_GPU=1 ./run.sh up    start without NVIDIA GPU access
set -e

IMAGE=airbumper:noetic
NAME=airbumper
VOLUME=airbumper_catkin_ws
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "$HERE/../.." && pwd)"

case "${1:-}" in
build)
    docker build -t "$IMAGE" "$HERE"
    ;;
up)
    if docker ps -a --format '{{.Names}}' | grep -qx "$NAME"; then
        docker start "$NAME" > /dev/null
        echo "Container '$NAME' started (it already existed)."
        exit 0
    fi
    # Let local containers open windows on the X server (XWayland under Wayland)
    command -v xhost > /dev/null && xhost +local:root > /dev/null
    # PRIME offload: on laptops whose display runs on the Intel/AMD iGPU, make OpenGL (Gazebo,
    # GPU LiDAR, RViz) use the NVIDIA GPU instead of failing on the iGPU driver.
    GPU_ARGS=(--gpus all -e __NV_PRIME_RENDER_OFFLOAD=1 -e __GLX_VENDOR_LIBRARY_NAME=nvidia)
    [ "${NO_GPU:-0}" = "1" ] && GPU_ARGS=(--device /dev/dri)
    docker run -d --name "$NAME" \
        "${GPU_ARGS[@]}" \
        --network host --ipc host \
        -e DISPLAY="${DISPLAY:-:0}" \
        -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
        -v "$REPO":/workspace/repo \
        -v "$VOLUME":/catkin_ws \
        "$IMAGE" > /dev/null
    echo "Container '$NAME' is running. Open a shell with: ./run.sh shell"
    ;;
shell)
    docker exec -it "$NAME" bash
    ;;
down)
    docker rm -f "$NAME" > /dev/null && echo "Container '$NAME' removed (volume '$VOLUME' kept)."
    ;;
status)
    docker image ls "$IMAGE"
    docker ps -a --filter "name=^${NAME}$"
    docker volume ls --filter "name=^${VOLUME}$"
    ;;
*)
    sed -n '2,9p' "$0"
    exit 1
    ;;
esac

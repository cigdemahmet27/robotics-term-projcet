#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
IMAGE_NAME="${IMAGE_NAME:-air-bumper-ros2:jazzy}"

echo "Building ${IMAGE_NAME} from ${SCRIPT_DIR}..."
docker build --tag "${IMAGE_NAME}" "${SCRIPT_DIR}"

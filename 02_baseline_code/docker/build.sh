#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BASELINE_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"

IMAGE_NAME="${IMAGE_NAME:-air-bumper-baseline:noetic}"
BUILD_JOBS="${BUILD_JOBS:-3}"

echo "Building ${IMAGE_NAME} from ${BASELINE_DIR} (BUILD_JOBS=${BUILD_JOBS})..."
docker build \
    --file "${SCRIPT_DIR}/Dockerfile" \
    --build-arg "BUILD_JOBS=${BUILD_JOBS}" \
    --tag "${IMAGE_NAME}" \
    "${BASELINE_DIR}"

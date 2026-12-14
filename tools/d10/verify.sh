#!/usr/bin/env bash
set -eo pipefail
out=${1:?provide a fresh output directory}
mkdir "$out"
out=$(realpath "$out")
repo=$(cd "$(dirname "$0")/../.." && pwd)
ws_module=${D10_WEBSOCKETS_MODULE:-/usr/lib/python3/dist-packages/websockets}
docker run --rm --network none --shm-size 128m --user "$(id -u):$(id -g)" \
    -v "$out:/run-d10" -v "$repo:/source:ro" -v "$ws_module:/dependencies/websockets:ro" \
    -e ROS_DOMAIN_ID=183 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST -e ROS_LOG_DIR=/run-d10/ros \
    -e PYTHONDONTWRITEBYTECODE=1 -e HOME=/run-d10 \
    repair-rmf:jazzy bash /source/tools/d10/inside.sh

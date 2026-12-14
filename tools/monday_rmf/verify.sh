#!/usr/bin/env bash
set -euo pipefail
repo=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)
rmf=$(realpath "$1")
out=$(realpath -m "$2")
mkdir "$out"
mkdir "$out/a02"
revision=6ab726f
git -C "$rmf" archive "$revision" | tar -x -C "$out/a02"
git -C "$out/a02" apply --unidiff-zero "$repo/tools/monday_rmf/a02-move-permit.patch"
git -C "$rmf" rev-parse "$revision" > "$out/a02-sha"
docker run --rm --network none --user "$(id -u):$(id -g)" -e HOME=/tmp -e PYTHONDONTWRITEBYTECODE=1 \
  -v "$repo:/coop:ro" -v "$out:/out" -v "$out/a02:/rmf:ro" --entrypoint bash repair-rmf:jazzy -c '
    set -eo pipefail
    source /opt/ros/jazzy/setup.bash
    export ROS_LOG_DIR=/out/ros-logs
    colcon --log-base /out/build-logs build --base-paths /coop /rmf --build-base /tmp/build \
      --install-base /tmp/install --packages-up-to repair_bringup repair_rmf >/out/build.log 2>&1
    source /tmp/install/setup.bash
    source /rmf/scripts/env_poc.sh
    unset FASTRTPS_DEFAULT_PROFILES_FILE
    cd /out
    python3 -u /coop/tools/monday_rmf/verify_live.py /out
' 2>&1 | tee "$out/console.log"

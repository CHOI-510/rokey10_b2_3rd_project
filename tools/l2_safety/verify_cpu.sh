#!/usr/bin/env bash
set -euo pipefail
repo=$(cd "$(dirname "$0")/../.." && pwd)
adapter=$(realpath "${1:?path to B03 adapter 3b8dbc8}")
out=${2:?new output directory}
shift 2
mkdir "$out"
out=$(realpath "$out")
prefix=${JAZZY_MSG_PREFIX:-/opt/ros/jazzy}
mkdir -p "$out/types/lib" "$out/types/python"
for package in nav2_msgs geographic_msgs; do
    cp -a "$prefix"/lib/lib"${package}"__*.so "$out/types/lib/"
    cp -a "$prefix/lib/python3.12/site-packages/$package" "$out/types/python/"
done
docker image inspect repair-rmf:jazzy --format '{{.Id}}' > "$out/image.txt"
docker run --rm --network none --shm-size 128m --user "$(id -u):$(id -g)" \
    -e HOME=/out -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
    -e CUDA_VISIBLE_DEVICES= -e PYTHONDONTWRITEBYTECODE=1 \
    -v "$repo:/coop:ro" -v "$adapter:/adapter:ro" -v "$out:/out" \
    --entrypoint bash repair-rmf:jazzy -c '
set -eo pipefail
source /opt/ros/jazzy/setup.bash
cd /out
colcon --log-base /out/build-logs build --base-paths /coop /adapter --parallel-workers 2 \
    --packages-up-to repair_navigation repair_rmf > /out/build.log 2>&1
source /out/install/local_setup.bash
export LD_LIBRARY_PATH="/out/types/lib:${LD_LIBRARY_PATH:-}"
export PYTHONPATH="/out/types/python:/coop/repair_database:/adapter:/adapter/tools/l2:${PYTHONPATH:-}"
export L2_FOLLOW_FIXTURE=/coop/tools/l2_itinerary/fake_follow_path.py
result=0
domain=187
for scenario; do
    export ROS_DOMAIN_ID=$domain ROS_HOME="/out/ros-$scenario" ROS_LOG_DIR="/out/ros-$scenario/log"
    mkdir -p "$ROS_HOME"
    mkdir "$scenario"
    date -u +%FT%TZ > "$scenario/start"
    status=0
    if [ "$scenario" = legacy ]; then
        timeout -k 10 120 python3 -u "$L2_FOLLOW_FIXTURE" --legacy > "$scenario/stdout" 2> "$scenario/stderr" || status=$?
    else
        timeout -k 10 120 python3 -u /adapter/tools/l2/verify.py --evidence "/out/$scenario" \
            --scenario "$scenario" --sim-tf --command-v1 --v8-ledger \
            > "$scenario/stdout" 2> "$scenario/stderr" || status=$?
    fi
    date -u +%FT%TZ > "$scenario/end"
    echo "$status" > "$scenario/exit"
    printf "%s %s\n" "$scenario" "$status"
    if [ "$status" -ne 0 ]; then result=1; fi
    domain=$((domain + 1))
done
exit "$result"
' scenarios "${@:-bidirectional}"

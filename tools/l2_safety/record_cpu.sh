#!/usr/bin/env bash
# Use the successful verify_cpu.sh build and a directory containing websockets >= 13.
set -euo pipefail
repo=$(cd "$(dirname "$0")/../.." && pwd)
adapter=$(realpath "${1:?B03 adapter}")
build=$(realpath "${2:?verify_cpu output}")
websockets=$(realpath "${3:?Python dependency directory}")
out=${4:?new output directory}
scenario=${5:-bidirectional}
revision=$(git -C "$adapter" rev-parse --verify "${6:-3b8dbc8f147d43e1d89bfaa5a1c6ecf115ca8a74}^{commit}")
mkdir "$out"
out=$(realpath "$out")
mkdir "$out/adapter-source"
printf '%s\n' "$revision" > "$out/adapter.revision"
git -C "$adapter" archive "$revision" | tar -x -C "$out/adapter-source"
python3 - "$out/adapter-source/tools/l2/verify.py" <<'PYEDIT'
from pathlib import Path
import sys
p = Path(sys.argv[1])
s = p.read_text()
anchor = "    probe.wait(ready, 'two fleet entries with independent pose and commission', timeout=45)"
assert s.count(anchor) == 1
p.write_text(s.replace(anchor, anchor + """

    def recorder_ready():
        try:
            result = json.loads(Path('/capture/recorder/preflight.json').read_text())
            return (result['verdict'] == 'PASS'
                    and 0 <= time.time_ns() - result['observed_ns'] < 1_500_000_000)
        except (OSError, ValueError, KeyError):
            return False

    probe.wait(recorder_ready, 'fresh independent idle preflight', timeout=10)
"""))
PYEDIT
docker run --rm --network none --shm-size 128m --user "$(id -u):$(id -g)" \
    -e HOME=/capture -e PYTHONDONTWRITEBYTECODE=1 \
    -v "$repo:/coop:ro" -v "$out/adapter-source:/adapter:ro" -v "$build/install:/out/install:ro" \
    -v "$build/types:/types:ro" -v "$websockets:/websockets:ro" -v "$out:/capture" \
    --entrypoint bash repair-rmf:jazzy -c '
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source /out/install/local_setup.bash
source /coop/tools/l2_validation/env.sh /capture/recorder
export PYTHONPATH="/websockets:/types/python:/coop/repair_database:/adapter:/adapter/tools/l2:${PYTHONPATH:-}"
export LD_LIBRARY_PATH="/types/lib:${LD_LIBRARY_PATH:-}"
export L2_FOLLOW_FIXTURE=/coop/tools/l2_itinerary/fake_follow_path.py
gates=(negotiation authority progress)
case "$1" in
    bidirectional) gates+=(yield) ;;
    moving-replan) gates+=(replan) ;;
    *) echo "unsupported recorded scenario: $1" >&2; exit 2 ;;
esac
timeout -k 10 85 python3 /coop/tools/l2_validation/run.py live /capture/recorder \
    --environment fake --robot robot1=0.67 --robot robot2=0.67 --clearance 0.10 \
    --control-db /capture/adapter/strict-v8.db --reservation rmf_request \
    --require "${gates[@]}" --seconds 65 > /capture/recorder.stdout 2> /capture/recorder.stderr &
recorder=$!
trap "kill $recorder 2>/dev/null || true" EXIT
for attempt in $(seq 1 50); do
    if [ -s /capture/recorder/server_uri.txt ]; then break; fi
    kill -0 "$recorder"
    sleep 0.1
done
export L2_RECORDER_URI=$(cat /capture/recorder/server_uri.txt)
adapter_rc=0
timeout -k 10 90 python3 /adapter/tools/l2/verify.py --evidence /capture/adapter \
    --scenario "$1" --sim-tf --command-v1 --v8-ledger \
    > /capture/adapter.stdout 2> /capture/adapter.stderr || adapter_rc=$?
echo "$adapter_rc" > /capture/adapter.exit
recorder_rc=0
wait "$recorder" || recorder_rc=$?
echo "$recorder_rc" > /capture/recorder.exit
test "$adapter_rc" -eq 0 && test "$recorder_rc" -eq 0
' recorded "$scenario"

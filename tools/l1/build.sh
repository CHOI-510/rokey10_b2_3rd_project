#!/usr/bin/env bash
set -eo pipefail
repo=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)
external=$(realpath "$1")
out=$(realpath -m "$2")
mkdir "$out"
mkdir "$out/adapter"
pin=$(python3 -c 'import sys,yaml; print(yaml.safe_load(open(sys.argv[1]))["adapter"]["revision"])' "$repo/repair_common/config/rmf_policy.yaml")
git -C "$external" archive "$pin" | tar -x -C "$out/adapter"
source /opt/ros/jazzy/setup.bash
colcon --log-base "$out/build-log" build --base-paths "$repo" "$out/adapter" \
  --build-base "$out/build" --install-base "$out/install" --packages-up-to repair_bringup repair_rmf
stamp="$out/install/repair_rmf/share/repair_rmf/l1-adapter-revision"
printf '%s\n' "$pin" > "$stamp"
source "$out/install/setup.bash"
python3 -c 'from pathlib import Path; import hashlib, importlib.util; print(hashlib.sha256(Path(importlib.util.find_spec("repair_rmf.adapter").origin).read_bytes()).hexdigest())' >> "$stamp"
dpkg-query -W 'ros-jazzy-rmf*' 'ros-jazzy-rmw-fastrtps*' > "$out/dependency-versions.tsv"

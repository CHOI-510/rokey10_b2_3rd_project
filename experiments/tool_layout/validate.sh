#!/usr/bin/env bash
set -euo pipefail
repo_root="$(git rev-parse --show-toplevel)"
cd "$repo_root"
isaac_dir="${ISAAC_DIR:-$HOME/isaacsim}"
usd_libs="$isaac_dir/extscache/omni.usd.libs-1.0.1+69cbf6ad.lx64.r.cp311"
export ROS_DOMAIN_ID=137
python3 -m py_compile isaacpjt/repair_shop/spawn.py isaacpjt/repair_shop/tool_setup.py \
  isaacpjt/repair_shop/arm_link.py experiments/tool_layout/check_tool_layout.py
env PYTHONPATH="$usd_libs" LD_LIBRARY_PATH="$usd_libs/bin" \
  "$isaac_dir/python.sh" experiments/tool_layout/check_tool_layout.py
./test.sh
git diff --check

#!/usr/bin/env bash
set -e
repo="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/jazzy/setup.bash
build="${REPAIR_BUILD_DIR:-$repo/.v2-build}"
mkdir -p "$build"
cd "$build"
exec colcon --log-base log build --base-paths "$repo" --build-base build --install-base install \
  --symlink-install --packages-ignore repair_openrmf "$@"

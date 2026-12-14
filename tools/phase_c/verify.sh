#!/usr/bin/env bash
# Run Phase C from the pinned external tree without changing its worktrees.
set -euo pipefail
coop=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
rmf=$(realpath "$1")
out=$(realpath -m "$2")
image=${3:-repair-rmf:jazzy}
revision=$(git -C "$rmf" rev-parse 'f04d7ec^{commit}')
mkdir -p "$out"
snapshot=$(mktemp -d "$out/phase-c-source.XXXXXXXX")
git -C "$rmf" archive "$revision" | tar -x -C "$snapshot"
git -C "$snapshot" apply --unidiff-zero "$coop/tools/phase_c/restart-e2e.patch"
printf '%s\n' "$revision" > "$snapshot/source-sha.txt"
bash "$snapshot/scripts/verify_control_backend.sh" "$coop" "$snapshot/result" "$image"

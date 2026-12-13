#!/usr/bin/env bash
set -euo pipefail

qa_checkout=$(realpath "${1:?usage: bash tools/recovery_qa/verify.sh REPAIR_RMF_QA_CHECKOUT}")
coop=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)
overlay=$(mktemp -d /tmp/repair-rmf-recovery-runner.XXXXXXXX)
qa_sha=651d90f5977a8525724dddfd9176233bb279bfe1
git -C "$qa_checkout" archive "$qa_sha" tests/recovery_qa repair_rmf config/fake2.graph.yaml | tar -x -C "$overlay"
cp "$coop/tools/recovery_qa/test_recovery.py" "$overlay/tests/recovery_qa/test_recovery.py"
printf 'QA overlay: %s (base %s)\n' "$overlay" "$qa_sha"
bash "$overlay/tests/recovery_qa/run.sh" "$coop"

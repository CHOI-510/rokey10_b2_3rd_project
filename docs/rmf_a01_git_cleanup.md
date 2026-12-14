# A01 Git 브랜치 정리 · 2026-12-13

협동3 기준 `4bd9bc195262c7e99df352f561a054017c4489a4`, A01 통합 코드 `3c3103f11750599a7fae875aacd36d10fa868826`, GitHub main `fccb66f82fe22cb274e1090c9aa8b24578e13b31`.

## 정리 전후

| 저장소 | 로컬 브랜치 전 → 후 | GitHub 브랜치 전 → 후 | 로컬 / 원격 삭제 |
|---|---:|---:|---:|
| 협동3 A01 공유 Git 저장소 | 3 → 3 | 20 → 20 | 0 / 0 |
| 협동3 R2 독립 검증 클론 | 2 → 2 | 위와 동일한 원격 | 0 / 0 |
| 별도 `repair_rmf` | 15 → 15 | 20 → 20 | 0 / 0 |

협동3의 로컬 브랜치 `main`, `local/rmf-final-20261213`, `local/rmf-l3-20261213`은 각각 기본, A01, A03 worktree에서 체크아웃 중이다. R2 검증 클론의 `agent/r2-intake-idempotency`는 작업 중인 로컬 전용 브랜치이며, `main`은 기준이다. `repair_rmf`의 로컬 15개도 전부 등록된 worktree의 체크아웃 상태다. 세 목록에서 삭제 가능한 로컬 브랜치는 0개다.

## 협동3 GitHub 브랜치 20개 · 전후 동일

| 브랜치 | 보존 판단 | 근거 |
|---|---|---|
| `main` | 유지 | 기본 브랜치 |
| `common/experiment-artifacts` | 승인 후 정리 후보 | #24 squash, `0a73811` ↔ `c6bc253` |
| `feat-20-db-stabilize` | 승인 후 정리 후보 | #21 squash, `b665f4e` ↔ `254c811` |
| `feat-22-lift-integration` | 승인 후 정리 후보 | #25의 `908e881`과 분기 전체의 stable patch-id가 같고 변경 경로의 최종 바이트가 동일 |
| `feat-gripper-gain-standalone` | 승인 후 정리 후보 | #29 squash, `8bff25c` ↔ `fccb66f` |
| `agent/l23-d10-fake-executor` | A01 공유 후 정리 후보 | `2c6c5fe`가 A01의 조상 |
| `agent/l23-d10-fsm-compat` | A01 공유 후 정리 후보 | `93b75dc`가 A01의 조상 |
| `agent/l23-d10-robot-identity-guard` | A01 공유 후 정리 후보 | `7e71bdb`가 A01의 조상 |
| `agent/l23-d7-d11-recovery-fix` | A01 공유 후 정리 후보 | `699eead`가 A01의 조상 |
| `agent/l3-request-idempotency` | 유지 | 워크 요청 접수 감사 및 재현 코드 고유 커밋 2개, A03 진행 중 |
| `feat-26-rmf-l23` | 유지 | A01과 A03 기준, 원격 RMF 통합 참조 |
| `feat-26-rmf-level1` | 유지 | A01에 조상으로 포함, 열린 PR [#28](https://github.com/CHOI-510/rokey10_b2_3rd_project/pull/28) |
| `agent/nav-integration` | 유지 | 열린 PR [#31](https://github.com/CHOI-510/rokey10_b2_3rd_project/pull/31) |
| `feat-27-dual-navigation` | 유지 | 열린 PR [#30](https://github.com/CHOI-510/rokey10_b2_3rd_project/pull/30) |
| `agent/four-robot-bringup` | 보존 | #31에 포함, main과 A01에는 미통합 |
| `agent/nav-validation` | 보존 | #31에 포함, main과 A01에는 미통합 |
| `agent/sensor-input` | 보존 | #31에 포함, main과 A01에는 미통합 |
| `feat-sensor-odom` | 보존 | #31에 포함, main과 A01에는 미통합 |
| `fix/pr30-navigation-stabilization` | 보존 | #31에도 `4f76a38`의 overlay 재검증 기록이 없음 |
| `docs/issue22-lift-retest` | 보존 | 실환경 리프트 실패 진단 `43d15bc`가 고유 |

main squash 후보 4개와 A01 전용 후보 4개는 조회 시 열린 PR의 head 또는 base에 없었고 데스크탑의 관련 worktree에서 체크아웃되지 않았다. 다른 팀원의 컴퓨터에서 사용 중인지 여부는 확인할 수 없었다. 승인 직전에 팀원 사용 여부와 GitHub tip 및 PR을 다시 확인한다. A01 전용 후보는 통합 SHA가 팀에서 접근 가능한 Git ref 또는 공유 백업에 보존된 뒤에 해당한다.

### Squash 비교

각 단일 커밋 쌍의 `git show --format= <sha> | git patch-id --stable` 결과와 그 커밋이 변경한 경로의 최종 `git diff`를 확인했다. 공통 실험 `be5f70945988e69c67d344d9933fbe9f31d86a52`, DB `88426ac541983ccf2e383fd94abd6eaaa486cef0`, 그리퍼 `fa6b495cb04d71b209ecb7e1b31b1d6fc984064b`다. 리프트 분기의 `git diff 254c811 e1fa16b`와 `git show --format= 908e881`의 patch-id는 `3981bc53a7d018f5e092b5e12ee59ae46cefa6a0`이고, 분기에서 변경한 40개 경로의 차이는 0이다. `git cherry`는 리프트의 5개 원본 커밋을 각각 비교하므로 이 squash를 탐지하지 못한다.

브랜치별 merge-base, tip, 조상 관계와 `git cherry` 집계는 실험 [TSV](../experiments/issue_026_a01/coop-ancestry.tsv)에 있다. 기준 merge-base는 최초 A01 `4bd9bc1`, 포함 여부와 미포함 커밋 수는 통합 코드 `3c3103f`를 사용했다.

## 별도 repair_rmf · 목록 전후 동일

- 로컬 15개는 원격과 이름이 같은 `main`, `agent/desktop-l1-cpu-qa`, `agent/integration-e2e`, `agent/l1-integration`, `agent/l1-observer-preflight`, `agent/l1-validation`, `agent/l2-bidir-moving-replan-qa`, `agent/l2-bidir-product-integration`, `agent/l2-bidirectional-proof`, `agent/l2-traffic`, `agent/l23-d7-d11-recovery-qa`, `agent/l23-integration`, `agent/negotiation-repro`와 로컬 전용 `local/rmf-l2-20261213`, `local/a04-gpu-readiness`다.
- GitHub 20개는 위 원격 공통 13개에 `agent/benchmark-instrumentation`, `agent/benchmark-instrumentation-qa`, `agent/l3-benchmark`, `agent/l3-integration-qa`, `agent/l3-task-management`, `agent/rmf-visualization`, `docs-roadmap`을 더한 목록이다. 열린 PR은 0개다. 외부 adapter·QA 브랜치는 이번 협동3 정리 후보에서 보존했다.

## 백업과 복원

Drive에 연결된 계정으로 기존 백업명, 날짜와 `.bundle`을 검색했다. 해당 Git 번들 또는 체크섬을 확인하지 못했다. 아래 경로는 A 데스크탑 로컬 저장소다. 기존 `~/rmf_safety_backup_20261213.tar.gz`의 SHA-256과 압축 전 두 번들을 검증했다. 협동3 기존 번들의 단일 복구 ref는 `c317c7b`이며, 기존 외부 번들은 48개 ref를 포함한다.

`/tmp/rmf-a01.Y1QGUzrN/git-audit/`에 임시 보존본을 만들었다. 최종 휴대용 번들, 복원 명령과 영속 보존 경로는 [A01 인계](../HANDOFF.md#다른-컴퓨터에서-복원)에 있다. 빈 bare 저장소에 import해 SHA와 refs를 대조했다. `origin/HEAD` 심볼릭 ref는 복원 시 `origin/main`으로 다시 설정했다.

| 파일 | 크기 (bytes) | 검증 범위 |
|---|---:|---|
| `coop-a01-all.bundle` | 35,814,071 | 협동3 GitHub 20개 tip, A01 통합 코드 및 L1 태그 |
| `r2-intake.bundle` | 15,465,729 | `agent/r2-intake-idempotency`의 `f552db7` |
| `repair-rmf-a01-audit.bundle` | 584,538 | 별도 저장소 로컬 및 GitHub refs, 당시 A02/A04 tip 포함 |

복원할 장비에 번들과 `bundles.sha256`을 복사하고 다음을 수행한다. `name`에는 표에 적힌 원래 브랜치 이름을 넣는다. 원격 후보의 전체 SHA는 TSV에 있다.

```bash
sha256sum -c bundles.sha256
git init --bare /tmp/coop-restore.git
git -C /tmp/coop-restore.git fetch /path/to/coop-a01-all.bundle 'refs/*:refs/*'
git -C /tmp/coop-restore.git symbolic-ref refs/remotes/origin/HEAD refs/remotes/origin/main
git -C /tmp/coop-restore.git fsck --full --no-reflogs
git -C /tmp/coop-restore.git branch "rescue/$name" "refs/remotes/origin/$name"
git -C /tmp/coop-restore.git rev-parse "refs/heads/rescue/$name"
```

로컬 전용 R2 복원은 `git fetch /path/to/r2-intake.bundle refs/heads/agent/r2-intake-idempotency:refs/heads/rescue/r2-intake`를 사용한다. GitHub에 이름을 돌려놓는 작업은 팀 승인 후 복구 브랜치의 SHA를 확인하여 비강제 push로 수행한다.

## 6fdbeda 이후 재감사

`git worktree list --porcelain`, `git for-each-ref`, 읽기 전용 `git ls-remote --heads origin`으로 다시 확인했다.

| 범위 | 로컬 브랜치 | 원격 heads | 삭제 가능한 로컬 브랜치 |
|---|---:|---:|---:|
| 협동3 공유 Git 저장소 | 3 | 20 | 0 |
| 별도 repair_rmf | 15 | 20 | 0 |
| R2 기준 검증 클론 `/tmp/rmf-a01.Y1QGUzrN/r2-source` | 1 | 해당 없음 | 0 |

협동3과 repair_rmf의 로컬 브랜치는 모두 등록된 worktree의 checkout에 대응한다. R2 기준 검증 클론에서는 `f552db7`을 가리키는 유일한 로컬 브랜치가 체크아웃되어 있다. 이번 검증에서 `r2-intake.bundle`을 복원한 임시 클론에도 동일하게 한 브랜치가 체크아웃되어 있다. 이전 R2 감사의 2개는 이전 기록의 수치이며 이번에 확인한 기준 검증 클론은 1개다.

두 원격의 실제 heads 이름과 SHA는 심볼릭 `origin/HEAD`를 제외한 로컬 추적 목록과 일치했다. 기존 원격 후보 분류를 유지했다. 원격과 로컬 브랜치 삭제는 0건이다. 원본 ref 목록과 worktree 경로는 이 호스트의 `/home/eunjeong/rmf_sprint_A/handoffs/A01-resume.sOzgMIbu/` 아래 `*-local-refs.tsv`, `*-remote-heads.tsv`, `*-worktrees.txt`에 있다.

재감사 도중 외부 worktree의 다른 작업으로 A03 tip은 `50781f7`, A02 tip은 `6ab726f`가 됐다. 두 브랜치 모두 체크아웃 상태다. 최종 비교용 로컬 refs는 같은 로컬 인계 디렉터리의 `coop-latest-local-refs.tsv` 및 `a02-latest-local-refs.tsv`에 있다.

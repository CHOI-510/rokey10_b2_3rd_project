# Repository instructions

## Agent workflow and pull requests

- 위임된 작업은 [협업 규칙](CONTRIBUTING.md)에 따라 구현·검증하고 담당 브랜치에 커밋,
  Push한 뒤 상세 PR을 생성하거나 기존 담당 PR을 갱신한다. 개별 작업의 Push·PR 제한을 우선 적용한다.
- 작업 범위 및 다른 담당자의 작업물을 보호한다. 원격 PR 병합과 보호 브랜치 변경은
  인간 PM 또는 지정된 관리자에게 맡긴다. 검증 결과와 남은 조건을 보고하고 검토를 요청한다.
- [PR 템플릿](.github/pull_request_template.md)에 재현 절차, 실제 검증 결과와 증거를 기록한다.

## Experiment & Validation Documentation

Record tests and experiments for every change in control and FSM, RMF, Nav2,
Isaac Sim, equipment, MoveIt, robot arms, vision, learning, GUI, Web, DB, and
regression or system integration. Start with the smallest comparison that can
answer the question. Keep failed runs and diagnostics alongside successful runs.
Use `tools/experiment/record_run.py` or produce the equivalent run layout
described in [experiments/README.md](experiments/README.md).

- Give each execution a unique run ID. Save the time window, host and software
  versions, Git SHA and branch, dirty state, command, exit code, configuration,
  conditions, hypothesis, and actual outcome. Store a reviewed configuration
  snapshot and diff for dirty runs. Preserve original stdout/stderr and copy
  fixed-path logs into the run before the next execution overwrites them.
- Record applicable measured values with units, sampling method and timebase.
  Distinguish simulation time, wall time, mock tests, and real physics. Mark
  unavailable values as null or N/A, untested items as NOT TESTED, and lost
  historical material as NOT RECOVERABLE.
- Keep measured CSV/JSON and plot source. Use comparable axes, indicate sample
  counts, and mark timeout or failure positions. Keep screenshots when available.
  Write a Korean report with purpose, conditions, results, limitations,
  reproduction steps, and evidence paths. Update the issue comparison for
  repeat runs and account for changed controls.
- Share reviewed lightweight reports, metrics, plots, manifests, and
  reproduction scripts in Git. Keep raw long logs, recordings, bags, models,
  DBs, dumps, generated USD, and caches in external storage. Record location,
  size, and access instructions without implying that local storage is shared.
  Never commit secrets. Rebuild the shared index from per-run metadata.
- Include run IDs, artifact paths, reproduction command, and missing measurements
  in handoff. Keep running the feature if recording fails and report the
  artifact failure separately.

## 기본 관제와 Open-RMF

기본 빌드와 시연은 [환경 세팅](docs/SETUP.md)의 `reservations` + Nav2 경로를 사용한다. Open-RMF는 [선택 확장 실행 절차](extensions/repair_openrmf/RMF_RUNBOOK.md)를 따른다. 구현 경계는 [아키텍처](docs/ARCHITECTURE.md), 당시 검증 근거는 [테스트와 완료 기준](docs/TESTING.md)에 둔다.

## PR #51 통합 기준

[PR #51 통합 상태](docs/PR51_BASELINE.md) · [실행 매뉴얼](docs/PR51_RUNBOOK.md)

## Assets and layout

에셋 경로 · 크기는 `repair_common/config/assets.yaml`, 로봇 자리는 `locations.yaml` 한 곳에만 적는다.
규칙과 바꾸는 순서는 [docs/OPS_CONFIG.md 「에셋 · 배치를 바꿀 때」](docs/OPS_CONFIG.md#에셋--배치를-바꿀-때-전원-공통). 장면 · 에셋 · 좌표 · 지도를 건드린
PR 은 올리기 전에 최신 main 을 합치고 `./test.sh` 와 `python3 tools/layout/check_shop.py` 를 통과시킨다.
로컬 복사본의 에셋 파일을 통째로 커밋하지 않는다 (#76 · #97 에서 옛 공구상자가 되살아났다).

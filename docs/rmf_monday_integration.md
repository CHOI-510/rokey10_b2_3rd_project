# 월요일 통합 후보 및 브랜치 감사

기준은 원격 main `08ae5a00fd913befec05158b29ee7f1b3d0349db`와 A01 `fbba826`이다. 로컬 `local/monday-integration-20261214`를 main 기준에서 분기하고 공통 조상 `fccb66f`부터 A01의 검증된 델타를 적용했다. `HANDOFF.md`는 main 쪽을 유지하고 A01 인계는 [별도 문서](rmf_a01_handoff.md)에 보존했다. 실험 인덱스는 양쪽 메타데이터를 사용해 재생성했다. 최신 주행·센서·비전·팔·리프트 및 Isaac 구현 디렉터리에는 변경이 없다. bringup의 변경은 관제 모드 파라미터 연결이다.

## 후보 대조

- main의 이전 감사 대비 새 first-parent 변경은 #30과 #31이다. #30의 주행·lift 2 대기 좌표와 #31의 four-robot·센서·DriveGate·도킹·클록 복구를 포함한다. 읽기 전용 GitHub 조회에서 #30/#31은 MERGED, #28은 OPEN이었다.
- A03 `50781f7`은 `c1118a2` 이후 문서·증거·검증 도구를 추가했다. A01이 이미 선택한 작업 접수·CLI·장비 잠금은 유지한다. A03의 겹치는 RMF backend·원장·D10은 기존 A01 배정·복구 경계를 기준으로 검토했다. A03 저자 기록 `a03-replay.zGpTaeew`의 재기동 후 열린 wire 추가 수락 1회는 아래 실험의 비교 기준이다.
- A02 `6ab726f`는 구역→장비 객체를 수신해 lane ACK를 보내고, DB에서 wire·로봇·현재 세션 제출 여부·미해제를 검증한다. 기존 실제 교차 시험 `81c7eb8a`, SQL 대조 `3ef4768e`를 재사용했다. 후속 A02 worktree는 이 시험의 pin에 포함하지 않았다. 새 실행은 pin의 복사본에 실행권 패치만 적용했다.

## RMF 동시 이동과 열린 wire

기본 `single`은 그대로다. `partitioned_fake`는 AMCL Fake 전용으로, 각 로봇에 한 개의 직사각형을 지정하고 서로 최소 2 m 떨어져야 한다. 관제는 기존 목적지 예약, 영속 원장, 팔·정지 확인을 거친다. 동시 이동 중에도 장비 동선 잠금은 전역 상호 배제다. 재시작·재실행·정지 미확인 hold는 다른 구역의 새 출발도 막는다. 어댑터가 같은 DB의 실행권 지원을 알리는 신호가 없으면 분리 구역 요청을 보내지 않는다.

DB v8은 wire당 목적지 좌표 및 선택적 구역 경계를 원장 claim과 같은 SQLite 트랜잭션으로 기록한다. 패치된 A02 adapter는 기존 소유권 검사 뒤 목적지·경계 검사를 거쳐 MoveTo 발행 전에 실행권을 원자적으로 한 번 소비한다. 응답 유실, adapter 재시작 또는 stop 뒤 같은 wire에 실행권을 다시 주지 않는다. 새 어댑터의 기존 세션 cutoff도 유지했다. 이 계약은 검증된 단일 MoveTo와 직선 보간 Fake 경로에 적용된다. 실측 graph·공유 구간·일반 Nav2 우회·장비와 함께 움직이는 정책에는 적용하지 않았다. 기존 외부 adapter를 그대로 쓰는 single 모드에서는 새 실행권 차단을 보장할 수 없다.

## 브랜치 정리안

| 분류 | 대상 및 정리 조건 |
|---|---|
| main에 포함됨 | `agent/nav-integration`, `feat-27-dual-navigation`, `agent/four-robot-bringup`, `agent/nav-validation`, `agent/sensor-input`, `feat-sensor-odom`은 현재 main 조상이다. 팀 사용 여부 확인 후 원격 정리 후보. |
| 기존 squash 및 중복 | 기존 감사의 `common/experiment-artifacts`, `feat-20-db-stabilize`, `feat-22-lift-integration`, `feat-gripper-gain-standalone` 분류를 유지한다. `fix/pr30-navigation-stabilization`의 고유 tip `4f76a38`은 main의 `fc3e8b1`과 동일한 변경 경로에 해당하고 최종 차이는 더 갱신된 `HANDOFF.md`만 남는다. 기존 보고서의 보존 판정을 중복 정리 후보로 갱신한다. |
| 월요일 후보 게시 후 재검토 | D10·복구 관련 네 원격 브랜치와 `feat-26-rmf-l23`은 기존 A01에 포함된다. `feat-26-rmf-level1`은 열린 #28 의존성 때문에 우선 유지한다. A01의 내용이 월요일 후보에 들어 있으므로 해당 PR과 중복 병합하지 않는다. |
| 고유 작업 보존 | `agent/l3-request-idempotency`의 감사 커밋 2개, `docs/issue22-lift-retest`의 물리 실패 진단, A03 `50781f7` 및 외부 A02 worktree는 보존한다. |
| 로컬 | 협동3 main·월요일 후보·A03는 checkout 중이다. `local/rmf-final-20261213`은 checkout이 풀렸으나 선형 후보의 조상이 아니므로 휴대용 번들 내 원본 ref를 검증한 뒤에만 삭제 후보로 둘 수 있다. 실제 로컬·원격 삭제는 0건이다. 외부 A02 저장소의 등록 branch들도 checkout 상태다. |

권장 PR 순서는 기존 #28 중복 경계 확인 → 협동3 A01 기준 기능 및 DB 마이그레이션 → 외부 A02의 소유권 패치와 CPU Fake 계약 → 분리 구역 동시 이동 옵션이다. 협동3은 기준 위 선형 커밋을 단계별 squash할 수 있다. A02의 최신 TF/strict 교체 이력은 pin과 별개이므로 작업자 검토를 거쳐 기존 이력을 보존하는 merge 후보로 둔다. A03 증거·검증 도구는 필요한 후속 자료만 선택한다. 최신 주행 #30/#31을 다시 올릴 PR은 없다.

## 재현 및 제한

```bash
out=$(mktemp -d /tmp/rmf-monday.XXXXXXXX)
bash tools/monday_rmf/verify.sh /path/to/repair_rmf "$out/live"
PYTHONPATH="$PWD/repair_database" python3 tools/monday_rmf/verify_permit.py "$out/live/a02" "$out/permit.db"
```

격리는 CPU Docker network none, ROS DDS 141 및 localhost로 수행했다. Isaac·GPU·실물·실측 graph·센서·시뮬레이션 시계는 NOT TESTED다. 원본 stdout/stderr, 로봇·adapter 로그, 스냅샷 및 SQLite는 로컬 인계 디렉터리 `/home/eunjeong/rmf_sprint_A/handoffs/A01-monday.rX028LLd/`에 보존했다. 원격 공유 경로가 아니므로 호스트에서 열람하거나 디렉터리를 복사한다.

A03 후속 `d9ecade`가 세션 중 확인됐다. 동일목적의 별도 grant 테이블을 병합하는 대신 A03의 `rmf_execution_grants`를 공통 계약으로 채택했다. v8은 v7의 `consumed_at`을 보존하고 선택적인 경계 열만 추가한다. 복구 및 정상 도착에서 이전 장소 예약과 transit은 종결 커밋 뒤에만 풀린다. A03 이력 전체 및 A02 후속 `8c3ac1e`는 이 후보의 병합 대상에 포함하지 않았다.

운영 권장 기준은 `single`이다. 분리 모드는 [검증 그래프](../tools/monday_rmf/fake2.graph.yaml)에서 각 MoveTo가 자신의 구역 안에서만 직선 보간되고 다른 MoveTo 발행자가 없는 격리 환경에 한정한다. 구성한 두 직사각형의 최소 간격은 2.4 m다. 혼재된 adapter 배포나 실제 공유 통로로 전환하려면 경로를 소비하는 백엔드와 별도 계약 및 실측 검증이 필요하다.

## 최종 검증 결과

| Run ID 끝자리 | 판정 |
|---|---|
| `d615ccc8` | 집중 원장 회귀 24건 통과. 기존 single, 분리 예약, DB 오류 직후 이전 예약 유지, A03 v7 소비 기록 이관 포함. |
| `b8072a39` | 실제 adapter SQL의 실행권 소비 경쟁 2건 중 1건 승인. 잘못된 로봇·좌표·구역과 같은 세션·새 세션 재전송 거절. |
| `50f1435f` | 최종 v8 Jazzy 12개 패키지, 두 로봇 완료 및 Action 겹침 **3.201 s**. 동일 adapter 원본·변경 본문, Core 재시작 후 원본은 모두 RMF 큐에 들어갔고 adapter가 차단했다. 세 시도 각각 약 6 s 관찰에서 추가 MoveTo UUID 0개, Fake 변위 0.000 m, 원래 원장 행 미해제 유지. |
| `dd6fbc70`, `fe6bb6df` | 초기 ROS 파라미터 인용과 재commission 조건으로 인한 실패를 보존. `f0f0f8aa`에서 RMF 자체 거절과 adapter 거절을 구별했고, `c4ba1504`에서 re-commission 후 각 replay를 adapter까지 전달했다. |

Action 중첩은 adapter의 두 수락~결과 벽시계 구간 교집합이다. Pose AMCL 샘플에서 각 replay 시작·끝 좌표를 대조했다. 각 경우는 단일 관측이며 주행 성능 분포는 수집하지 않았다. 명령과 전체 실행 ID는 [실험 인덱스](../experiments/issue_026_monday/)에 있다. Portable 번들과 SHA-256은 로컬 인계 디렉터리 아래 `portable/`에 보존한다.

번들 생성 전에 원본 인계 디렉터리는 21942268 bytes였다.

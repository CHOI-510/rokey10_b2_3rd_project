# D10 Booking 로봇 소유권 수정 및 검증

## 기준 비교

| 원격 브랜치 | HEAD | 직접 부모 | 변경 범위 |
|---|---|---|---|
| `feat-26-rmf-l23` | `4bd9bc195262c7e99df352f561a054017c4489a4` | `7e4bf6ee7957e8259fad84d4caf13a2b64d1528f` | Phase C 관제 회귀 기록 |
| `agent/l23-d10-fake-executor` | `2c6c5fe8e7dc26b528832b9836157f698d6461da` | `4bd9bc195262c7e99df352f561a054017c4489a4` | Fake 실행기, 장비 결과 콜백, Fake fleet 및 테스트 |
| `agent/l23-d10-fsm-compat` | `93b75dcfeb06fa6e594edf1957cb63755cdc2436` | `37f527f2256169bf321e55016bfd47011d9feebc` | D10 기준 이후 FSM/RMF 공존 테스트, 외부 로봇 재현, 보고 및 로그 |
| `agent/l23-d7-d11-recovery-fix` | `699eead7b3099cdefa8cee5c28251977194c6c27` | `c317c7b2bf04ac820e53cd6166998505479118d8` | D10 기준 이후 복구 원장, 예약과 정지 증거, 장비·시나리오 종결 기록 및 복구 QA |

수정은 FSM 공존 브랜치에서 분기했다. 복구 회귀는 별도 detached worktree에 복구 브랜치와 identity guard 패치를 함께 놓고 실행했다.

## 결함과 실행 흐름

기존 `deliver()`는 콜백 booking과 요청 시 생성한 소유권 토큰·Task ID를 확인한 뒤, 콜백의 `robot_id`를 그대로 Task에 추가했다. RMF의 실제 배정 로봇을 읽지 않았으므로 `robot2` booking이 `robot1`의 성공으로 기록될 수 있었다. 기존 재현에서 실제 배정은 robot2였고, 전달과 SQLite의 로봇은 robot1이었다. [기존 재현](D10_FSM_COMPAT_REPORT.md)

수정 후 관제가 수락한 booking ID와 action category·소유권 토큰·Task ID를 확인하고, 실행 핸들과 취소 여부, 중복, 만료, 설정된 장비 실행 허용 로봇을 검사한다. `RmfIo`가 상태 중계의 한 메시지에서 추출한 상태·fleet·로봇 세 값이 `underway`·설정된 fleet·콜백 로봇과 일치해야 한다. 배정 상태가 없거나 종료를 관측한 booking은 거절한다. 종료 뒤 과거 underway가 도착해도 장비 쪽 가드는 열리지 않는다.

최종 검증은 `FakeEquipmentExecutor.deliver()`에서 실행권 소비, Task 로봇 지정, `EquipmentManager.command()` 호출 직전에 수행한다. 거절 시 세 작업을 모두 건너뛰므로 올바른 동일 booking 콜백을 다시 받을 수 있다. 성공 경로의 장비 인터락과 SQLite 스키마는 기존 것을 사용한다.

## 테스트 결과

| 검증 | 판정 | 결과 |
|---|---|---|
| robot1 / robot1 및 robot2 / robot2 | PASS | 실제 Open-RMF 자동 배정. 각각 장비 실행 1회, RMF completed, 올바른 로봇의 SQLite SUCCESS 1건 |
| robot2 / robot1 및 robot1 / robot2 | PASS · REJECT | 각각 장비 명령 전 거절. Task 소유 로봇 기록, 장비 잠금, 장비 이력, SQLite SUCCESS 모두 0건 |
| 잘못된 로봇 뒤 정상 로봇 재전달 | PASS | 두 방향 모두 동일 booking을 다시 전달해 정상 완료 |
| 미수락·미존재·종료·만료 booking | PASS · REJECT | 실제 callback에서 미존재 booking을 거절. CPU 검사에서 배정 누락, 종료 상태, 만료, 취소 및 종료 뒤 지연 상태 재생을 거절 |
| 권한 밖 로봇·fleet, queued 상태·비어 있는 ID | PASS · REJECT | CPU 경계 검사에서 장비 실행과 성공 기록 0건 |
| 중복 전달·완료 | PASS | 같은 Task에서 추가 장비 실행 및 추가 SQLite 이력 0건 |
| 기존 FSM | PASS | 실제 노드의 기본 FSM 및 Fake 정비 smoke SUCCESS. 전체 CPU 회귀 157개 |
| 기존 D10 | PASS | 실제 Open-RMF dispatcher로 기존 8개와 추가 3개, 총 11개. SQLite 11개를 읽기 전용으로 다시 대조 |
| D7/D11 | PASS | 복구 브랜치에 identity guard 패치만 적용해 SAFE_HOLD·복구 QA 13개 통과. 복구 브랜치의 구현 변경은 이 작업 브랜치에 합치지 않았다. |

기간 값은 RMF 요청 직전부터 단조 증가 벽시계로 측정했다. 로봇별 1회이며 정지 실측, 센서, 시뮬레이션 시계 및 스크린샷은 N/A다.

| 배정 | 거절한 전달 로봇 | IN_PROGRESS (s) | RMF 종결 (s) |
|---|---|---:|---:|
| robot1 | robot2 | 2.494 | 2.810 |
| robot2 | robot1 | 2.463 | 2.779 |

## 실행 증거

| 테스트 | Run ID |
|---|---|
| CPU 단위 및 회귀 157개 | [run_20261212T165654211381Z_jeong_d10_guard_unit_5d63c8be](experiments/issue_026_rmf_backend/run_20261212T165654211381Z_jeong_d10_guard_unit_5d63c8be/report.md) |
| 기존 FSM smoke 및 RMF/Fake 11개 | [run_20261212T165652738397Z_jeong_d10_guard_live_cb17799a](experiments/issue_026_rmf_backend/run_20261212T165652738397Z_jeong_d10_guard_live_cb17799a/report.md) |
| SQLite 11개 대조 | [run_20261212T165908083598Z_jeong_d10_guard_sql_e9f07f00](experiments/issue_026_rmf_backend/run_20261212T165908083598Z_jeong_d10_guard_sql_e9f07f00/report.md) |
| D7/D11 호환 회귀 13개 | [run_20261212T165719653885Z_jeong_d10_guard_recovery_82897666](experiments/issue_026_rmf_backend/run_20261212T165719653885Z_jeong_d10_guard_recovery_82897666/report.md) |

## 재현과 한계

```bash
run=$(mktemp -d /tmp/d10-guard-repro.XXXXXXXX)
ROS_DOMAIN_ID=185 PYTHONDONTWRITEBYTECODE=1 \
  PYTEST_ADDOPTS="-o cache_dir=$run/cache --basetemp=$run/pytest" bash test.sh
bash tools/d10_compat/verify.sh "$run/live"
python3 tools/d10_compat/check_sqlite.py "$run/live"
```

E2E는 `repair-rmf:jazzy`, Docker `--network none`, DDS 도메인 184와 localhost 발견을 사용한다. D7/D11은 별도 복구 worktree에서 아래와 같이 재현한다. 기존 `repair_rmf` QA 저장소는 읽기 전용이며, `651d90f5977a8525724dddfd9176233bb279bfe1`가 필요하다.

```bash
recovery=$(mktemp -d /tmp/d10-guard-recovery-repro.XXXXXXXX)
git worktree add --detach "$recovery/coop" 699eead7b3099cdefa8cee5c28251977194c6c27
git diff 93b75dcfeb06fa6e594edf1957cb63755cdc2436 HEAD -- \
  repair_control/repair_control/rmf_backend.py \
  repair_control/repair_control/fake_equipment_executor.py \
  repair_control/test/test_rmf_ledger.py \
  repair_control/test/test_fake_equipment_executor.py > "$recovery/guard.patch"
git -C "$recovery/coop" apply "$recovery/guard.patch"
bash "$recovery/coop/tools/recovery_qa/verify.sh" /path/to/repair_rmf
```

일반 관제 요청과 외부 본체 adapter 사이의 D10 연결, 프로세스 재시작 이후의 D10 소유권 복원, 실물 장비·GPU·Isaac은 NOT TESTED다. 검증은 격리된 RMF 상태 중계를 배정의 권위 있는 출처로 전제한다.

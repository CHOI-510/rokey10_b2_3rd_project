# D10 FSM/RMF 공존 및 통합 경계 검증

기준은 협동3 `agent/l23-d10-fake-executor`의 `2c6c5fe8e7dc26b528832b9836157f698d6461da`다. 기존 관제, RMF dispatcher, EasyFullControl, Fake D10 executor 및 SQLite를 실행했다. 이 브랜치에는 테스트, 문서 및 증거만 있다. FSM과 독립 D10은 같은 DDS 도메인에서 각자의 DB를 사용했다. 동일 DB, 장비 또는 예약 관리자에 대한 동시 접근은 NOT TESTED다.

## 검증 결과

| 검증 항목 | 판정 | 관측 및 범위 |
|---|---|---|
| 1. 기본 실행 모드 | **PASS** | `move_backend`를 지정하지 않은 실제 `ControlNode`가 FSM으로 시작했다. 기존 CLI smoke가 실제 ROS Fake 주행·팔·비전 서버를 거쳐 정비 수락, 운반, ASSISTING, 작업 완료, 회수, SUCCESS를 관측했다. |
| 2. FSM에서 D10 미실행 | **PASS** | 같은 격리 ROS 도메인에 독립 D10 노드가 살아 있는 상태에서 FSM 작업을 완료했다. FSM 관제의 RMF task API publisher와 장비 이력은 없었다. |
| 3. 유효한 booking 없이 실행 거절 | **PASS · 독립 D10** | 실제 RMF Custom Action callback에서 빈 booking 및 관계없는 booking을 전달했을 때 기존 `deliver`가 모두 거절했다. 실행 수는 0, 장비 잠금도 없었다. |
| 4. 다른 로봇의 작업 거절 | **FAIL · 기존 코드 결함** | 실제 배정 callback의 booking과 설명을 유지하고 전달 인수의 로봇만 바꾸면 실행을 수락했다. 장비가 한 번 실행됐고 잘못된 로봇 ID의 SQLite SUCCESS와 RMF completed가 남았다. |
| 5. 지연 및 Offline의 잠금 | **PARTIAL · 인터페이스 부재** | 지연 시 IN_PROGRESS에서 잠금이 있었고 완료 후 해제됐다. 응답 누락은 TIMEOUT과 RMF canceled 후에도 메모리·SQLite 잠금을 보존했다. 접수 전 Offline은 실행 및 신규 잠금 없이 거절했다. 실행 중 Fake readiness를 내릴 때 잠금은 유지됐으나, 이미 실행 중인 Fake 명령은 정상 완료했다. 실행 중 접속 상실을 결과로 전달하는 D10 계약은 검증할 수 없다. |
| 6. 중복 Task 전달 | **PASS · 동일 실행** | 실제 배정에서 같은 callback을 재전달해도 장비 실행과 장비 이력은 각각 한 건이었다. 종결 이후의 중복 완료도 추가 이력을 만들지 않았다. |
| 7. 장비/RMF/SQLite 일관성 | **PASS · 상태 및 건수** | 정상, 장비 실패, 지연, Offline, 무응답, 중복, 취소에서 장비 결과 및 예약 상태를 실제 RMF terminal과 SQLite task 및 장비 이력에 대조했다. 다른 로봇의 소유권 기록 실패는 4번에 포함한다. |
| 8. FSM으로 전환 시 기존 작업 보존 | **BLOCKED · 런타임 미구현 / FAIL · 재시작 기대 불충족** | RMF 관제에서 ROS 파라미터 변경은 성공했지만 백엔드는 RMF 그대로였다. 동일 DB에 대해 실제 FSM 관제를 재시작하면 ASSISTING이었던 T002가 기존 시작 정책에 따라 CANCELED로 기록된다. 같은 작업 단계의 중복은 없었다. 진행 중 RMF/D10 작업을 FSM으로 넘기는 경로는 검증할 수 없다. |

## 통합 경계와 분류

- **미구현** · 관제의 `move_backend:=rmf`는 이동 백엔드를 선택한다. 정상 관제 `WorkRequest`에서 D10을 호출하는 경로와 실행 중 FSM으로 전환하는 경로는 없다. 독립 D10의 PASS를 본체 연동 PASS로 확대할 수 없다.
- **인터페이스 부재** · Fake client는 접수 전 readiness와 명령 종료 결과를 제공한다. 실행 중 Offline을 독립적인 상태 전이로 알려 주는 계약은 없다. 소유권 검사는 booking/category/description을 대조한다. 배정 로봇과 전달 로봇이 맞는지는 대조하지 않는다.
- **기존 코드 결함** · 다른 로봇 ID가 전달되어도 실행된다. 런타임 파라미터 변경 성공은 실제 백엔드 전환을 나타내지 않는다. 재시작 취소는 기존 문서화된 시작 정책으로, 무중단 전환 요구를 충족하지 않는다.
- **테스트 환경 한계** · Fake readiness 주입은 DDS 통신 단절이나 물리 장비 전원 차단을 재현하지 않는다. 실제 정지 시간과 물리 이동은 N/A. GPU, Isaac, 실장비 및 본체 adapter 통합은 NOT TESTED.

## 재현

```bash
run=$(mktemp -d /tmp/d10-compat.XXXXXXXX)
bash tools/d10_compat/verify.sh "$run/live"
python3 tools/d10_compat/check_sqlite.py "$run/live"
```

`verify.sh`의 종료 코드 0은 관측값과 알려진 결함 재현이 테스트 기대에 맞았음을 뜻한다. 위 결과표의 FAIL/BLOCKED는 그대로다. 로컬 `repair-rmf:jazzy` 이미지와 순수 Python `websockets` 디렉터리를 사용한다. Docker는 `--network none`, DDS 도메인 184, localhost 발견으로 격리한다. 변경 가능한 데이터는 새 출력 디렉터리에 기록한다.

## 실행 기록과 측정

| 실행 | 종료 코드 | Run ID |
|---|---:|---|
| 초기 공존 검증 | `1` | [run_20261212T163325958869Z_jeong_d10_fsm_compat_acc71918](experiments/issue_026_rmf_backend/run_20261212T163325958869Z_jeong_d10_fsm_compat_acc71918/report.md) |
| 두 번째 공존 검증 | `143` | [run_20261212T163502850628Z_jeong_d10_fsm_compat_2d60eb91](experiments/issue_026_rmf_backend/run_20261212T163502850628Z_jeong_d10_fsm_compat_2d60eb91/report.md) |
| 두 번째 실행 SQLite 검증 | `0` | [run_20261212T163618084324Z_jeong_d10_fsm_compat_db_148fed8a](experiments/issue_026_rmf_backend/run_20261212T163618084324Z_jeong_d10_fsm_compat_db_148fed8a/report.md) |
| 최종 공존 검증 | `0` | [run_20261212T163930089570Z_jeong_d10_fsm_compat_104f6490](experiments/issue_026_rmf_backend/run_20261212T163930089570Z_jeong_d10_fsm_compat_104f6490/report.md) |
| 최종 SQLite 검증 | `0` | [run_20261212T164144801462Z_jeong_d10_fsm_compat_db_709ad932](experiments/issue_026_rmf_backend/run_20261212T164144801462Z_jeong_d10_fsm_compat_db_709ad932/report.md) |

세 라이브 실행은 같은 기준 코드와 데이터 설정을 사용했다. 컨테이너 이미지 ID는 `9b04c567fa22`, Python 3.12.3, Jazzy RMF fleet adapter 및 dispatcher 2.7.2, rclpy 7.1.11이다. 첫 실행은 테스트의 잠금 관측 구간에서 실패했다. 두 번째 실행은 분기 관측을 마쳤으나 테스트 프로세스 종료 대기가 끝나지 않아 해당 컨테이너를 중지했다. 최종 실행에서 직접 실행한 테스트 ROS 바이너리와 제한된 정리 절차를 검증했다.

각 시나리오는 1회다. 시간은 요청 직전부터 단조 증가 벽시계로 측정한 초 단위 값이다. OFFLINE은 실행에 들어가지 않아 IN_PROGRESS가 N/A다. TIMEOUT의 종결 시각은 실제 응답 누락 뒤 RMF 종결을 관측한 시점이다. 실물 정지, 시뮬레이션 시간, 센서 및 스크린샷은 N/A다.

| 시나리오 | 장비 결과 | RMF 종결 | IN_PROGRESS (s) | 종결 (s) | 잠금 유지 |
|---|---|---|---:|---:|---|
| complete | COMPLETE | completed | 2.267 | 2.572 | 아니오 |
| failure | FAILED | canceled | 2.235 | 2.541 | 아니오 |
| delayed | COMPLETE | completed | 2.055 | 2.737 | 아니오 |
| offline | OFFLINE | canceled | N/A | 2.287 | 아니오 |
| missing | TIMEOUT | canceled | 2.329 | 3.370 | 예 |
| redelivery | COMPLETE | completed | 2.321 | 2.658 | 아니오 |
| cancel | CANCELED | canceled | 2.224 | 2.266 | 아니오 |
| duplicate_completion | COMPLETE | completed | 2.318 | 2.655 | 아니오 |
| offline_during_run | COMPLETE | completed | 2.229 | 3.063 | 아니오 |

[로그](experiments/issue_026_rmf_backend/run_20261212T163930089570Z_jeong_d10_fsm_compat_104f6490/logs) · [실패 재현 JSON](experiments/issue_026_rmf_backend/run_20261212T163930089570Z_jeong_d10_fsm_compat_104f6490/failure_reproduction.json)

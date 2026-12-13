# 협동3 B02 운영 장애 복구 QA

기준 main `08ae5a00fd913befec05158b29ee7f1b3d0349db`, 월요일 후보 `d82af4f3cead58edd15728a9ed7a42d456d0d5f3`. B02 변경은 QA 시험과 인계 자료다. 기본 FSM CPU/Fake 정상 기능 GO는 기존 판정으로 유지한다. 아래 재현 결함 때문에 **무인 장애 복구 및 전체 Real 운영은 NO-GO**다. 최신 strict RMF 주행도 기존 NO-GO다.

## 장애 복구 매트릭스

| # | 주입 조건과 증거 | CPU/Fake | 상태·자원·복구 판정 | 실설비 |
|---|---|---|---|---|
| 1 | Core 유지, Qt 창 닫기 및 GuiNode 제거 → 작업 취소 → 창/노드 재생성. `test_gui_reconnect` | PASS | 같은 작업 ID와 취소 행, 재고가 Core/DB/GUI에 일치. 접수 행 1개. 창을 다시 열면 현재 스냅샷 수신. | PC 간 단절 및 GUI 프로세스 강제 종료 UNVERIFIED |
| 2 | GUI 전송 Future에서 첫 응답 보류, 진행 중 및 종료 후 재송신. `test_gui_retry_after_delayed_reply`, 기존 `test_work_admission.py` | FAIL | 진행 중 같은 작업장은 거절. 종료 뒤 재전송은 새 ID·두 번째 실행 시작·재고 추가 차감. 별도 멱등 API는 동일 키 동시 요청과 재기동 재시도에서 1회 접수. D1. | 현장 네트워크 패킷 지연·유실 UNVERIFIED |
| 3 | 음성 진입점·연동 명세 필요. 공통 접수 API에 빈 품목 목록·미등록 품목·미등록 작업장 주입. `test_invalid_work_payload_does_not_admit` | UNVERIFIED | 음성 인식 및 동일 발화 중복 처리는 확인할 진입점이 전달 후보에 없다. API 입력 3건은 거절, 작업·재고 변경 0. | 마이크·ASR·발화 중복 UNVERIFIED |
| 4 | Vision 응답 누락 후 늦은 성공, 서비스 unavailable. `test_vision_fault_releases_workplace` 2건 | PASS | 3회 인식 시도 후 FAILED, 늦은 응답으로 pick 없음. 재고 반환 및 작업장 접수 잠금 해제, 정지 로봇의 stock 점유 유지. Vision 회복 뒤 다른 로봇이 다른 작업장에서 운반·정비·회수 완료. 공유 Vision 장애 중 Vision 의존 작업은 같은 서비스 영향을 받음. | 센서·서비스 실단절 및 실물 재고 UNVERIFIED |
| 5 | Arm 결과 누락, `stop_home_failed` 실패, 타임아웃 후 늦은 응답. `test_arm_uncertain_outcome_blocks_retry` 2건, 기존 `test_robot_client.py` | FAIL | 주행 차단과 타임아웃 취소는 동작. 팔 정지 미확인에도 Pick 목표가 총 3회 전송됨. D3. | 팔 정지·접힘·실제 집기 UNVERIFIED |
| 6 | Lift raise 결과 누락, 동작 중 lower 및 차량 출고 요청, 이후 늦은 성공과 Core 재생성. `test_lift_missing_result_and_restart` | FAIL | BUSY 충돌 거절, 타임아웃 후 unknown 및 출고 차단, 늦은 결과 단독으로 unknown 해제 없음. 재시작 후 lowered 기본값으로 출고 수락. D5. | 위치 센서·정지 확인·차량 인터록 UNVERIFIED |
| 7 | robot1 Arm 연결 미준비, robot1/2 지정 요청. `test_offline_robot_does_not_block_other_admission` 및 기존 A01 로봇 격리 증거 | PASS | robot1 OFFLINE 표시와 지정 접수 거절, robot2 접수·실행 시작. A01 Fake RMF 기록상 robot1 취소 중 robot2 이동 완료. 정지 미확인 공유 transit은 다른 로봇 신규 출발까지 보류하는 정책. | 다중 로봇 네트워크 단절 중 실주행 UNVERIFIED |
| 8 | 파일 DB의 미완료 작업을 남기고 Core 노드·executor 새로 생성, 새 GUI 수신. `test_core_restart_gui_history`, 기존 `test_recovery.py` | FAIL | DB의 고아 작업은 CANCELED, 재고 수량은 복구. GUI와 Core 작업 목록에서는 해당 ID가 사라짐. D2. | 강제 종료 시점별 운영 환경 및 실물 대조 UNVERIFIED |
| 9 | Arm 취소 후 성공 결과를 타임아웃 전/후 도착시킴. `test_arm_success_after_active_cancel`, `test_late_result_after_canceled_terminal` | FAIL | 타임아웃 전 취소 후 성공이 클라이언트에서 True로 반환됨. D4. 타임아웃 후 CANCELED 종결 및 충돌 종결 콜백에서는 DB/게시 메시지 상태·재고·예약 유지 PASS. | 실제 Arm 목표 상태 및 취소 경합 UNVERIFIED |
| 10 | Vision 실패 후 자원 및 다른 작업 접수, 장비 영속 잠금 기존 회귀. `test_vision_fault_releases_workplace`, `test_equipment_locks.py`, `test_work_admission.py` | PASS | 처리 실패 시 업무 활성 잠금과 로봇 task_id 해제, 장애 로봇 점유 보존. 장비 미확인 구역은 유지, 확인 결과와 잠금 삭제 커밋으로 해제. DB 접수 실패는 재고·태스크·키 롤백. Lift 예외는 #6. | 물리 동선·점유 해제 UNVERIFIED |

## 재현 및 결함

Ubuntu 계열 ROS 2 Jazzy, colcon, PyQt5, pytest, PyYAML 환경에서 별도 체크아웃의 루트에서 실행한다. 런타임 인자는 쓰기 가능한 새 디렉터리로 지정한다. ROS_DOMAIN_ID 218, 격리 ROS_HOME, localhost discovery, Qt offscreen을 사용한다. 기본 실행은 발견한 결함을 그대로 실패로 반환한다.

```bash
out=$(mktemp -d /tmp/b02-recovery.XXXXXXXX)
bash tools/b02_recovery/run.sh "$out" -q --tb=short tools/b02_recovery/test_faults.py -k 'gui_retry_after_delayed_reply'
# 아래의 -k 이름만 바꾸면 나머지 결함을 개별 재현할 수 있다.
```

| ID | `-k` 식과 관측 | 최소 수정 후보 |
|---|---|---|
| D1 | `gui_retry_after_delayed_reply`. 무응답 상태에서 T001 종료 후 동일 시도 재송신 → T002 및 재고 5→3. 진행 중 중복은 거절. | Qt GUI를 기존 IdempotentWorkRequest로 연결. 한 사용자 제출 의도의 키를 최초 전송 전에 만들고 같은 시도의 재전송·재접속에도 보존. 명시적 새 작업에서만 새 키 발급. |
| D2 | `core_restart_gui_history`. DB T001 CANCELED, 동일 재고 수신, 새 Core 상태의 tasks와 GUI 표시 행 0. | 재기동 취소·기존 종결 작업의 읽기 모델을 DB에서 복원해 상태 발행에 포함. 작업 순번은 기존 DB 경로를 유지하고 복원 행의 실행·활성 잠금은 생성하지 않는다. |
| D3 | `arm_uncertain_outcome_blocks_retry`. `stop_home_failed` 또는 결과 누락 → arm_safe False와 주행 거절, 같은 Pick 단계에서 3회 목표 제출. | 미확인 결과(수락 미확정 포함)를 명시적으로 분리. 미확인 시 해당 Arm으로 새 명령을 내보내기 전에 중단하고 종료·안전 자세 확인을 요구. 확인된 실패에만 기존 재시도 적용. |
| D4 | `arm_success_after_active_cancel`. 목표 수락 뒤 취소 전송, 기존 목표에서 성공 수신 → RobotHandle이 True 반환. 취소 전 수락 대기만 검사하는 현재 판정의 공백. | 현재 목표의 취소 의도를 목표별로 기록하고, 결과의 반영 직전에 해당 취소 및 guard를 재확인. 작업의 논리 종결과 품목의 물리 상태는 별도 기록해 성공을 추정하지 않고 대사. |
| D5 | `lift_missing_result_and_restart`. raise 결과 누락 및 취소 요청, 구역 잠금 DB 0행, 재시작 후 lowered → 주차장 출고 Fake 목표 접수. | Lift 명령 진행·위치 불명 상태를 송신 전에 영속 기록. 재시작 시 복원하고 권위 있는 종료/위치 확인까지 Lift 및 관련 입출고를 격리. DB commit 실패 시 명령 미발행. |

## 시험 경계와 증거 재사용

- Qt 창과 실제 ROS 서비스·상태 메시지를 같은 프로세스의 노드들로 실행했다. Core 재시작은 executor/노드 종료 및 SQLite 재개방으로 재현했다. 이 환경에서 UDP 소켓은 제한되어 프로세스 간 DDS 및 실제 네트워크 장애 시험은 UNVERIFIED다. 요청 지연은 held Future, 장비 결과 누락은 Fake endpoint에서 주입했다.
- Vision timeout 25 ms, Arm timeout 25/250 ms, Lift timeout 250 ms는 시험용 벽시계 설정이다. 물리 지연 기준이나 분포로 사용하지 않는다. SQLite 파일은 각 시험의 임시 경로에 생성했다. GPU·Isaac 실행 0회.
- 사용자 제공 기존 개인 노트북 결과 `b7a0daa` Fake E2E 9 PASS, `b7533a5` A01 회귀 70 PASS는 정상 기능 참고값으로 재사용한다. 두 SHA 객체와 원본 로그는 제공 자료에서 확인되지 않아 독립 검증하지 않았다.
- `rmf_transfer_round3`의 A01-monday portable HEAD는 d82af4f 전체 SHA와 일치한다. 후보의 `docs/rmf_monday_integration.md`와 `tools/recovery_qa/test_recovery.py` 및 전달본 recovery QA 로그(각각 13 PASS)에서는 A01의 범위 안에서 예약 복구·오프라인 격리·종결 결과 일관성 증거를 재사용했다. 후보 이전 로그는 현재 B02 시험 수에 더하지 않았다.
- `rmf_round3_extra`의 A03 종료 SHA `d9ecade`와 A02/A04 portable 자료를 작업 경계 확인에 사용했다. B01 preflight, RMF 실행권·itinerary·교통 예약 복구, A04 기록기는 각 담당의 기존 범위다.

## B02 실행 기록

`run_20261213T060859709439029Z_b02_system`에서 시험 SHA `88f963002064248d1c65386216d4f01ae9bbbc63`로 63건 실행했다. **57 PASS, 6 FAIL, 0 SKIP**. 신규 장애 주입은 13건(7 PASS, 6 FAIL), 기존 회귀 재사용은 50 PASS다. 실패 6건은 결함 D1~D5의 재현이며 D3에서 두 가지 실패 조건을 검증했다. 매트릭스 10개 항목 기준으로는 **4 PASS, 5 FAIL, 1 UNVERIFIED**다.

별도 portable 증거에 실행 명령·환경·설정 해시, 시작/종료 시각, 종료 코드 1, 원본 stdout/stderr, JUnit, 테스트별 JSON을 포함했다. 초기 부분 실행과 중간 회귀 로그 및 DB는 B02의 로컬 `evidence/`에 보존했다. 물리 측정값은 수집하지 않았다.

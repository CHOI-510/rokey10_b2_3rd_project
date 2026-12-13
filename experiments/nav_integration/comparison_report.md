# agent/nav-integration CPU/Fake 통합 검증 비교

기준: `agent/nav-integration` (merge 3건 + DriveGate EKF reset 연결). Jazzy CPU, Isaac/GPU 미사용.
**Fake/CPU로는 물리 주행 성능을 판정하지 않는다.** 모든 물리 지표는 N/A, GPU_VALIDATION_PENDING.

## 1. 병합 입력 (모두 원격 HEAD와 일치 확인)
| 브랜치 | SHA | 비고 |
|---|---|---|
| fix/pr30-navigation-stabilization (P0) | 4f76a38 | feat-sensor-odom 9c59049 의 조상에 포함 |
| feat-sensor-odom (P1) | 9c59049 | agent/* 3개의 공통 기반 → 병합 기준선 |
| agent/sensor-input | 8db3177 | 병합, 충돌 없음 |
| agent/four-robot-bringup | 531d734 | 병합, 충돌 없음 |
| agent/nav-validation | 478025f | 병합, 충돌 없음 (QA 도구·문서만) |

## 2. 신규 변경
- `drive_gate.py`: 센서 모드에서 `/clock` 역행 감지 시 `<ns>/reset`(std_srvs/Empty, robot_localization EKF)을 비동기 호출.
  ack 전·실패·timeout·서비스 부재 동안 새 MoveTo 거부 + 활성 goal 래치 정지. 실패 시 1 s 간격 재시도. ack 이후에는 reset 이후 stamp의 `odometry/filtered`와 신규 IMU/휠 샘플을 다시 요구. GT 모드는 EKF reset 클라이언트를 만들지 않음(동작 불변).
  새 파라미터 `ekf_reset_timeout_sec`(기본 3.0). ROS 인터페이스 변경 없음.
- `check_synthetic_wheel_odom.py`: WheelOdometry의 `/clock` freshness 검사에 맞춰 메시지 stamp와 함께 sim clock 전진 (기존 스크립트 결함, 제품 변경 아님).
- 신규 도구: `check_ekf_reset_recovery.py`, `check_move_to_servers.py`, `run_nav_integration_fake.sh`, `run_mode_launch_check.sh`.

## 3. 결과 (최종 판정 Run)
| 항목 | Run ID 끝 | 결과 |
|---|---|---|
| DriveGate 단위 | (pytest) | 28 passed (신규 5건 포함) |
| 실제 EKF + /clock 역행 (recover / no_service / 응답없음) | fd764e4f | 3/3 PASS. recover: reset ack 후 차단 사유 해제 |
| Fake 2대 | 25827002 | exit 0. robot1/2 MoveTo success, robot3/4 서버 응답 없음, 관제 4대 등록 |
| Fake 4대 스폰 + 2대 주행 | 169cd324 | 위와 동일 (Fake에서는 Isaac 스폰 여부를 구분하지 못함 — 2대 Run과 사실상 동일 토폴로지) |
| Fake 4대 독립 주행 | 5a0c3bb8 | 4대 동시 MoveTo success |
| robot.launch GT 기본 | aad3e624 | wheel_odometry 미기동, EKF·move_to_server 기동 |
| robot.launch 센서 (합성 rank-3 fixture) | 2625fec6 | wheel_odometry + EKF + `/robot1/reset` 노출 |
| 센서 모드 + 기본(빈) wheel YAML | 6a5175e4 | launch가 명시적으로 거부 (미확정 계수 임의 설정 없음) |
| smoke (fake_all) | 920e9949 | exit 0 |
| Control 배정 partial / full | cb4d39c7 / c01611ff | exit 0 |
| Control DB 재시작 | 1d327f68 | exit 0 |
| Web + GUI(offscreen) + DB | b062f541 | exit 0 (HTTP/WS/작업요청·취소/브리지 재시작) |
| DriveGate DDS bench 5종 | 60da3efb 3b2d7589 18ea1301 73663cb4 ae543ed2 | 모두 exit 0 (수정된 drive_gate.py 대상) |
| 합성 wheel odom 정상/clock-reset | 138196f4 / fd31d43a | exit 0 |
| Jazzy array 파라미터 | 0d816f1d | exit 0 |

pytest(CPU): test.sh 106, repair_navigation 61, repair_bringup 17, isaacpjt/repair_shop 19 passed.
colcon build `--symlink-install --parallel-workers 2`: 12 패키지 성공, 16.4 s (stderr는 setuptools 경고만).

## 4. 실패·부적합 Run (삭제하지 않고 보존)
| Run | 원인 |
|---|---|
| 5d4b515d 8c266aac 5b51997f (domain 162) | `ros2 action list` daemon 캐시 판정 불안정. 5b51997f는 exit 0이나 판정 방식 무효 → 대체 |
| ab355f0b 53581214 b18795fa (domain 187) | graph probe가 Control의 ActionClient만으로도 endpoint를 인식 → robot3/4 오탐. `wait_for_server`로 대체 |
| 2e152226 4f9f1a7f | 합성 행렬 rank 부족(1)으로 wheel_odometry가 거부; 2e152226은 daemon 타이밍으로 노드 목록 누락 |
| a77a2cb6 | `ros2 service list` spin 시간 부족 → 서비스 미관측 (2625fec6로 대체) |
| ce32ba7e 7108183b 71eeebf0 87086d97 99cf290c | 필수 인자 누락 호출(제 호출 오류). web은 관제 스택 선기동 필요. 60da3efb… 등으로 대체 |
| bdf862f4 | 스크립트가 WheelOdometry의 /clock freshness 검사를 반영하지 않음 → 스크립트 수정 후 138196f4 |
| dfba53b5 | web 단독 실행은 관제 스택 부재로 timeout. b062f541(control_allocation web)로 대체 |

## 5. 한계
- NOT TESTED: `check_drive_cutoff.py`(독립 fault 주입 필요; 5555c6f 기준 기존 결과만 존재), GUI 실디스플레이, 실제 브라우저, RMF fleet adapter 실가동.
- EKF reset의 실제 효과(Isaac 시계 역행 후 filtered odom 복귀 시간)는 GPU에서만 측정 가능. 지표: null.
- Fake 2대 vs 4대 스폰+2대 주행은 Isaac 스폰 측 차이를 CPU에서 검증할 수 없다 (GPU_VALIDATION_PENDING).

## 6. 보관 위치
- Git 공유: 보고서, metadata/summary, 스크립트, 로그, 그림.
- **로컬 전용(공유 아님)**: 각 Run의 `*.db`, `*.sqlite`, `web_tmp/` (이 작업공간 `/home/eunjeong/3rd_project_ws/src/repair_project/experiments/nav_integration/run_*/`, 합계 약 18 MiB 중 일부). 로컬 `.git/info/exclude`로 제외. 필요 시 팀 저장소 외부 저장소에 별도 복사.

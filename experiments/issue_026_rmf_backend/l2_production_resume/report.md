# L2 제품 통합 재개 체크포인트

복구 브랜치 `checkpoint/l2-resume-2688627`은 원본 `2688627`을 가리킨다. 코드 후보는 `5debed1b1b10cd7b21f19981da207bf777b1e7b9`이며 L1 안전 반영점은 `ef25597`이다. CPU 및 Isaac Adapter는 독립 클론 `bafe4f9c49a18ef7a24e6eaea4b5a548d2823525`를 사용했다. 보존 Fake 캡처의 Recorder는 `4be1f365ec1ce1b1ef4056f131513b2e7d9f8ae1`이며 재판정은 후보에 포함된 `tools/l2_validation`을 실행했다. 실험 메타데이터의 HEAD와 코드 후보가 다른 실행은 같은 메타데이터의 dirty diff를 함께 적용한 조건이다.

| 시험 | 판정 | 실제 관찰 |
|---|---|---|
| 양방향 협상 및 이동 중 재계획 | PASS, 기존 Fake | 실제 Schedule, 기존 두 Fake의 최소 표본 중심 거리 각각 2.402 m 및 2.405 m |
| moving-terminal-hold | FAIL, 이번 Fake | 지연된 Action 종결과 정차 후 만료 구간 거절 및 재계획 요청 관측. 다음 승인 없이 verifier terminal timeout |
| Recorder 보존 라이브 재판정 | UNVERIFIED, Fake | 협상·재계획·권한 PASS. 진행 판정에 필요한 DDS 요청 이벤트가 없음. fixture는 Adapter의 direct-request 메서드를 호출 |
| 집중 Control·Ledger·Recorder | PASS, Mock/CPU | 54 통과, 1 스킵 |
| Graph 및 DriveGate | PASS, CPU/Jazzy | Graph 3, DriveGate 28 통과 |
| 전체 단위 시험 | FAIL, CPU | 170 통과, 1 스킵, 장비 Fake 실행기 4 실패. 같은 4건을 원본 `2688627`에서도 재현 |
| 두 로봇 Isaac/Nav2 사전 검증 | PASS | 두 네임스페이스의 LiDAR, odom, map→odom TF, MoveTo, NavigateToPose 및 Collision Monitor stop/scan 활성 |
| 실제 Schedule 등록 및 Control 동시 요청 | PASS | 참가자 robot1=0, robot2=1. 두 Control 소환이 약 14.1 ms 간격으로 RMF에 큐잉되어 각각 booking 수락 |
| T1 | NOT TESTED | 개별 도착 시험 미실행 |
| T2 | FAIL | `stock_wait`/ `waste_wait` 두 요청의 승인이 약 12 s 내 성립하지 않아 양쪽 취소. MoveTo 승인·실행 없음 |
| T3–T8 | NOT TESTED | Isaac 경쟁 통로, 교차점, 주행 중 지연·취소·정차·E-stop·최종 도착 미실행 |

보존 Fake 라이브 재판정은 두 로봇의 원형 footprint 반경 0.67 m를 사용했다. 유효 TF/odom 인접 표본과 0.25 s 최대 공백을 기준으로 기록기 wall time에서 동시 이동을 약 20.319 s로 추정했다. 최소 보간 중심 거리 2.445 m, 원형 footprint 간 여유 1.105 m, 속도 표본 커버리지 100%. 물리 접촉은 미측정이다. Isaac 통합에서는 양쪽 정차를 확인하지 못해 원장 예약을 유지했다. Isaac 동시 주행 시간, 이동 경로의 최소 이격, 충돌, 이동 중 대기, 도착 및 예약 해제 실측치는 N/A다.

## 재현 및 다음 실행

- CPU 실패 재현 (등록된 Docker 그룹 사용) `sg docker -c "bash tools/l2_safety/verify_cpu.sh /abs/independent-adapter /tmp/new-l2-cpu moving-terminal-hold"`.
- Live Graph 생성 `PYTHONPATH=repair_common python3 -m repair_common.rmf_graph --common repair_common/config --map repair_navigation/maps/shop.yaml --nav repair_navigation/params/nav2_params.yaml --out /tmp/new-l2-graph --robots robot1 robot2`.
- Isaac/Nav2는 Jazzy·FastDDS·LOCALHOST·빈 전용 Domain에서 `pc_a.launch.py robots:=robot1,robot2 use_sim_time:=true l2_live_execution:=true`. RMF Docker는 `--network host --ipc host`. Adapter는 Live Graph, 두 robot ID, TF, strict traffic, concurrent motion, L2 command 필수, Control과 같은 소유권 DB를 지정한다. 실험 스크립트와 정확한 인수는 아래 run의 `commands.sh` 및 `config/live.sh`에 있다.
- 공용노트북 GUI/태블릿에서는 같은 예약 DDS 환경과 후보 설치를 source하고, 위 실험의 headless Control 프로세스를 **대신하여** `ros2 launch repair_bringup pc_b.launch.py robots:=robot1,robot2 move_backend:=rmf rmf_transit_mode:=negotiated rmf_pose_source:=tf rmf_allowed_waypoints:="$ALLOWLIST" db_path:="$DB" gui:=true web:=true`. `ALLOWLIST`는 Graph `manifest.json`의 live_allowlist를 쉼표로 연결한 값이다. GUI 또는 작업자 웹에서 로봇과 승인 목적지를 선택한다. 이 L2 GUI/태블릿 경로는 미검증이다.
- 종료는 `ros2 service call /control/estop std_srvs/srv/SetBool '{data: true}'` 후 두 Action 종결과 fresh pose/odom 정차를 확인하고, 자신이 실행한 Control/Adapter/Nav2/Isaac 순서로 종료한다. 미확인 예약은 DB에 유지한다.
- 다음 트레이스는 두 Control booking의 Schedule Set, NegotiationNotice/Conclusion/Ack 및 승인 직전의 TF·정차 상태를 함께 기록한다. 충돌 없는 초기 경로와 이전 승인 만료 후 새 계획에서 동일한 두 참가자 승인 관문이 대기를 유발하는지 구분한다. 최신 main 통합은 협동 장비 구역 인터락, MoveTo/DriveGate 제어권 및 기존 FSM 회귀 확인 후 검토한다.

## 증거 위치

경로는 RTX 2060 호스트 `jeong`의 로컬 저장소다. 해당 호스트의 파일 읽기 권한이 필요하다.

- `/tmp/l2-resume-cpu.BRhZIx/runs/moving-terminal-hold/run_20261214T085636604357Z_jeong_moving-terminal-hold_245d23b5` (568K)
- `/tmp/l2-resume-baseline.sJvRTu/runs/equipment-baseline/run_20261214T085855118579Z_jeong_equipment-baseline_52879449` (364K)
- `/tmp/l2-resume-final-unit.72Edg3/l2-candidate-regression/run_20261214T090037793325Z_jeong_l2-candidate-regression_9f209a59` (520K)
- `/tmp/l2-resume-nav-retry.yUd2C9/runs/two-robot-nav-scoped-retry/run_20261214T090317374414Z_jeong_two-robot-nav-scoped-retry_054870bc` (736K)
- `/tmp/l2-core-targeted.ymgjYL/runs/l2-core-targeted/run_20261214T091721693488Z_jeong_l2-core-targeted_dca81523` (380K)
- `/tmp/l2-core-graph-check.kjaqIK` (456K)
- `/tmp/l2-core-isaac.jxXBQc/runs/control-isaac-rmf-pair/run_20261214T091814162566Z_jeong_control-isaac-rmf-pair_74903cda` (972K)
- `/tmp/l2-core-two-fleet.2NS9vl/runs/control-isaac-two-fleet/run_20261214T092213607423Z_jeong_control-isaac-two-fleet_26821e8b` (1016K)
- `/tmp/rokey-b2-replan-1797214193` (76M)
- `/tmp/rokey-b2-live-1797215098/recorder` (3.5M)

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

## 승인 관문 재현

기존 원격/PR HEAD `e8cbbea4627a348aa085a74020052f1a04ecca37`, 제품 후보 `5debed1`, Adapter `bafe4f9`. 추적용 Adapter 변경은 [패치](approval-trace.patch)에 보존했다. 발급 조건과 timeout의 동작 변경은 없다.

| 시점 | 관측 |
|---|---|
| 기존 Isaac T2 wall 1797240163.609 / .623 s | 두 booking 큐잉, 참가자 0/1. 원장 레코드 두 건 `accepted`. 원본에 DDS Set/Notice/Ack 캡처가 없어 각 plan/version 및 최초 누락 이벤트는 복구 불가. 승인과 MoveTo UUID 및 lease 미발행. |
| 재현 T1 wall 1797242832.851 s | Control booking `repair-control-ab1e40a4-1594-4914-962d-0143a0204e73` 수락 |
| T1 wall 1797242833.698 s | 참가자 0, callback plan 0, Set 0/itinerary version 0. ROS sim 2.808333479 s, TF와 odom 2.791666812 s, steady 171164.355197217 s, Adapter DB 소유권 true. 정차 미확인 관문에 걸리지 않았고, 첫 차단은 `conflict=None`: Notice와 선택된 Conclusion/Ack 없음. |
| T1 wall 1797242845.701 s | Adapter 취소 수락. 승인, MoveTo 및 FollowPath 미발행. 최종 정차·이격·동시 이동은 미측정. |
| 보존 CPU wall 1797238638.586 s | conflict 1의 결론과 참가자 1 plan 2005/Set 9 및 참가자 0 plan 2005/Set 19 Ack 확인. |
| CPU wall 1797238641.726–.827 s | robot2의 terminal 뒤 pose 정차가 확인된 후 ROS sim 132.555033927 s에서 승인 구간 끝 130.248280022 s의 만료 감지. RMF 재계획 요청. |
| CPU wall 1797238651.844 / 1797238653.736 s | 참가자 1 plan 2007/Set 11, 참가자 0 plan 2006/Set 25 관측. 보존 캡처에는 새 Set에 대한 후속 Notice·Conclusion·Ack 없음. 원래 Ack가 새 Set과 불일치하여 같은 `approved_pair`에서 차단. |

두 실패는 승인 관문을 공유한다. T1에는 협상 라운드 자체가 없고 CPU에는 후속 Set과 일치하는 새 합의가 없다. UUID/lease는 이 관문 뒤에서 생성되므로 최초 실패가 아니다. 안전 계약에서 양 참가자의 선택·Ack를 필수로 유지할 경우 충돌이 없는 T1에는 승인 근거가 생기지 않는다. 이후 검토에는 공식 Schedule의 현행 revision에 대한 충돌 없는 실행 권한 증명을 도입할지 결정해야 한다. 이 경우 실제 충돌의 Notice/Conclusion/Ack와 재승인 경계는 별도로 유지해야 한다.

- T1 진단 및 명령 `/tmp/l2-approval.ZU6Ej2/runs/isaac-t1-approval-trace/run_20261214T100643649731Z_jeong_isaac-t1-approval-trace_836a8edb`. 재개는 Adapter 독립 클론에 패치를 적용하고 해당 run의 `commands.sh` 및 `config/t1.sh`를 사용한다. 새 출력 경로를 지정한다.
- 집중 승인 가드 5건 PASS `/tmp/l2-approval.ZU6Ej2/runs/approval-guard-targeted/run_20261214T100837335572Z_jeong_approval-guard-targeted_22819589`. 직전 실행은 ROS 메시지 overlay 누락으로 import 실패했고 같은 상위 디렉터리에 보존했다.
- T1 FAIL. T2 재실행 및 T3–T8 NOT TESTED. 이번 변경에는 이동 승인 동작의 수정이 포함되지 않는다.

## 네이티브 비충돌 검사 검증

`tools/l2_safety/native`는 현행 Database revision, 두 참가자의 plan/itinerary version 및 ROS·steady freshness를 비교한 뒤, 공식 RMF profile과 `rmf_traffic::DetectConflict`로 두 경로 및 정지 점유를 검사한다. 현재 검사의 범위는 정지 상태에서 곧 출발하는 단일 지도·단일 route이며 주행 중 route, 정보 누락, 위치·자세 불일치, 협상 상태 미확인 및 활성 협상은 비충돌 발급 대상에서 제외한다. lease 자료구조는 동일 revision에 서로 다른 참가자의 두 slot을 허용하며 만료/취소 시 정차 확인 전 교체를 막는다. Recorder는 기존 Conclusion/Ack 근거가 일치하는 Action을 `negotiation_confirmed`로 분류한다. 비충돌 라이브 증거 형식은 아직 지원하지 않는다.

- CPU 공식 Jazzy 라이브러리 기본 검사 7, Database revision/pose 6, lease/협상 15건 통과. `/tmp/l2-native-guards.1GnEyl/native-rmf-schedule-guards/run_20261214T115013272045Z_jeong_native-rmf-schedule-guards_c046e15b`. 재현은 기존 이미지에서 run의 `commands.sh` 사용. 초기 타입 namespace 컴파일 실패 기록은 `/tmp/l2-native-guards.5EWCOf`에 있다.
- Recorder 집중 13건 통과, 1건 스킵. `/tmp/l2-native-guards.WCvMfU/native-rmf-schedule-guards/run_20261214T111618897831Z_jeong_native-rmf-schedule-guards_59ff664b`.
- 공식 `rmf_ros2` 태그 `2.7.2` / `95a7562098cc3894b59a52a30b7de7f7890cfc1a`의 Schedule 소스를 기존 Jazzy 이미지에서 CMake configure 완료. `/tmp/l2-schedule-build.5iTEt2/runs/native-schedule-build/run_20261214T114835634669Z_jeong_native-schedule-build_8a0a676c`.
- 남은 런타임 경계는 공식 Schedule `schedule/Node.cpp`의 DB 쓰기 잠금과 협상 상태 아래 검증·발급을 결합하고, Adapter의 DB/UUID 경계와 Executor의 즉시 폐기·정차를 연결하는 부분이다. 기존 mirror 및 `RequestChanges`는 비동기이며 read와 외부 발급을 원자화할 수 없다. 진행 중 itinerary 평가와 재승인·철회 추적이 연결되기 전에는 신규 경로가 명령을 발급하지 않는다.
- 이번 집중 시험 이후 moving-terminal-hold와 Isaac T1~T8은 재실행하지 않았다. 기존 협상 경로와 DriveGate/Collision Monitor 설정은 유지했다. 동시 주행 시간과 실제 이격은 이번 실행에서 N/A다.

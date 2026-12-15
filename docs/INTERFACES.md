# ROS 2 인터페이스

> [PR #51 통합 상태](PR51_BASELINE.md) · [실행 매뉴얼](PR51_RUNBOOK.md)

정의는 [repair_interfaces](../repair_interfaces/README.md), ROS 이름은 `repair_common/repair_common/names.py`에서 관리한다. `robotN`은 `robots.yaml`에 있는 `robot1`~`robot4`다.

| 이름 | 타입 | 호출자 → 서버 / 입력 → 출력 |
|---|---|---|
| `/work/request` | WorkRequest | GUI·웹·CLI → 관제 / 품목 배열, 작업장, 품목 순서의 지정 로봇 → 수락, 작업 ID, 메시지 |
| `/work/done` | WorkDone | GUI·웹·CLI → 관제 / 작업 ID → 수락, 메시지 |
| `/work/cancel` | TaskCancel | GUI·웹·CLI → 관제 / 작업 ID → 수락, 메시지 |
| `/robot/summon` | Summon | GUI·웹·CLI → 관제 / 로봇 ID, 장소 이름 → 수락, 메시지 |
| `/inventory/adjust` | InventoryAdjust | GUI·웹·CLI → 관제 / 품목, 증감량 → 수락, 수량, 메시지 |
| `/control/estop` | std_srvs/SetBool | GUI·웹·CLI → 관제 / 정지 설정 → 결과, 메시지 |
| `/control/status` | SystemStatus | 관제 → GUI·웹·CLI / 로봇, 작업, 장소, 재고, 이벤트 및 정지 상태 |
| `/robotN/move_to` | MoveTo | 관제 → 주행 / map 기준 x·y(m), yaw(rad), mode → success |
| `/robotN/pick_place` | PickPlace | 관제 → 팔 / PICK=0(품목, PoseStamped), PLACE=1(품목, preset) → success, message (취소면 `stopped` = 접힘까지 확인 · `stop_unconfirmed` · `stop_home_failed`, 접기 실패는 `home_failed`) |
| `/cooperative_transport` | CooperativeTransport | 관제 → 협동 브리지 / 작업 ID, 두 로봇 ID, 픽업·수령·복귀 장소 → 수행 결과와 로봇별 정지 확인 |
| `/vision/detect` | Detect | 관제 → 비전 / 로봇 ID, 품목 → success, `robotN/base_link` 기준 PoseStamped · 관제 대기 40 s |
| `/robotN/amcl_pose` | PoseWithCovarianceStamped | 주행 → 관제 상태판 |
| `/equipment/command` | EquipmentCommand | GUI·CLI → 관제 / 장비 ID, operation(`stop` 포함), target → 수락, 메시지 |
| `/<장비>/equipment_task` | EquipmentTask | 관제 → 장비 서버(fake 또는 bridge) / operation, target → success, message 및 phase 피드백 |

`/control/status` 의 `equipment[]`(EquipmentState)에 장비별 상태·위치·적재·명령이, `bays[]`(BayState)에 정비구역별 차량·리프트·작업이 들어간다. 장비 상세는 [장비 문서](EQUIPMENT.md).

WorkRequest의 작업장이 비어 있으면 첫 번째 작업장을 선택한다. 로봇 지정이 비어 있으면 자동 배정한다. Nav2에는 로봇별 `navigate_to_pose`를 사용한다.
MoveTo의 mode는 `TRANSIT`(Nav2 도착), `WAIT`(Nav2 도착 후 필터 오도메트리로 연속 1초 정지 확인), `FINAL`(기존 정밀 정렬)이다. 빈 문자열은 `FINAL`과 같고 그 외 값은 거절한다. `WAIT` 후 출발은 다음 관제 요청을 기다린다. 모드와 관계없이 기존 안전 경로를 사용한다. Action 타입 해시가 바뀌므로 사용 노드는 같은 정의로 재빌드·재기동해야 한다.
 장비 namespace와 명령은 [장비 문서](EQUIPMENT.md)를 참고한다.

## Isaac 표준 브리지 계약

| 방향 | namespace 내부 이름 | 메시지 |
|---|---|---|
| 구동 → Isaac | `cmd_vel`, `joint_command` | Twist, JointState |
| Isaac → ROS | `scan`, `odom`, `joint_states` | LaserScan, Odometry, JointState |
| Isaac → ROS | `wrist_cam/rgb`, `wrist_cam/depth`, `wrist_cam/camera_info` | Image, Image, CameraInfo |
| Isaac → ROS | `tf`, `tf_static` (각각 `/robotN/tf`, `/robotN/tf_static`) | TFMessage · 프레임 접두사 없음 (`odom` · `base_link` · `laser`) |
| 비전 → Isaac | `wrist_cam/observe` | Bool · Detect 처리 중에만 0.2 s 마다 · 끊기고 2 s 뒤 팔 접기 |
| 팔 서버 → Isaac | `arm_cmd` | String · `"<id> pick <item>"` \| `"<id> place <preset>"` \| `"<id> stop"` |
| Isaac → 팔 서버 | `arm_result` | String · `"<id> ok"` \| `"<id> fail <이유>"` |
| 장비 bridge → Isaac | `/<장비>/equip_cmd` | String · `"<id> <op> [target]"` \| `"<id> stop"` |
| Isaac → 장비 bridge | `/<장비>/equip_result` | String · `"<id> ok"` \| `"<id> fail <이유>"` \| `"<id> phase <text>"` |

팔 연동 (0.5차 ~): Isaac 은 `repair_interfaces` 를 import 할 수 없어서 팔 동작을 Isaac 이 직접 실행하고, `pick_place_server` 가 PickPlace 액션과 위 문자열 토픽을 번역한다.
`id` 는 팔 서버가 만드는 `<세션>-<번호>` (서버를 재시작하면 세션이 바뀜) 이고 Isaac 은 받은 id 를 그대로 돌려준다. 액션이 취소되면 `"<id> stop"` 을 보내고 Isaac 은 그 동작을 버린 뒤 `"<id> fail stopped"`. 명령마다 결과는 반드시 하나 (없으면 팔 서버가 `timeout` 파라미터(기본 240 s) 뒤 실패 · 관제 pick/place 대기는 270 s).
손목 영상은 `observe` 신호가 있고 팔이 비어 있을 때만 관측 자세로 옮겨 발행한다. 구독만으로는 팔이 움직이지 않는다.
팔 단계 제한은 sim 35 s(`arm.step_timeout`), 접기 제한은 sim 20 s 이고 둘 다 wall 90 s 가 상한이다(먼저 닿는 쪽). 취소 뒤 팔 서버는 95 s 기다린다.
`ok` · `stopped` 는 팔이 접힌 뒤에만 보낸다. 못 접으면 `fail home_failed`(정지 요청이었으면 `stop_home_failed`).
관제는 `timeout` · `stop_unconfirmed` · `stop_home_failed` · `home_failed` · `timeout_<단계>` · `*_unverifiable` · 액션 결과 없음이면 재인식 · 재시도 없이 그 로봇을 FAILED(확인 필요)로 둔다.
`preset`: `tray`(작업장 트레이 위) · `rack`(공구정리대 책상 위) · `bin`. 유효한 Detect pose는 `<id> pick <item> <x> <y> <z> <yaw>` (m, rad)로 전달한다. 좌표 없는 PICK은 prim 기반 경로를 사용한다. 노드의 `observed_pick` 설정은 엄격히 검증한 pose를 `pick_cv`로 전달한다. 협동 브리지는 `/coop_cmd`와 `/coop_result`의 String을 사용한다.

0.5차 robot1 장면은 저장된 RTX 스캔 그래프를 사용한다. Isaac은
`scan`, `odom`, 레이저 정적 TF와 전역 `/clock`을 발행하고 `cmd_vel`을
구독한다. EKF는 `odom → base_link`, AMCL은 `map → odom`과 관제용
`amcl_pose`를 발행한다. 0.5차는 팔 문자열 브리지와 fake Detect를
사용하므로 JointState와 손목 카메라 토픽은 0.5차 실행의 필수 연결이 아니다.

커스텀 타입을 바꾸면 은정 리뷰 후 세 PC에서 같은 커밋을 빌드하고,
fake 및 실제 연결에서 필드를 확인한다.

# B03 strict RMF L2 실행 계약

프로젝트는 월요일 기준 `d82af4f`에 A01 `9687377`의 itinerary 백엔드만 이식한다. Adapter는 A02 `bda5f59`에서 시작한다. 두 저장소를 한 쌍으로 사용한다. A04 `4be1f36`은 관측과 판정에 사용한다.

## 제어 경계

| 항목 | A01 실험 | A02 기준과 B03 연결 |
| --- | --- | --- |
| 외부 Action | `/<robot>/l2_move`와 별도 토큰 | 기존 `/<robot>/move_to`와 Action UUID |
| 승인 데이터 | `l2_itinerary`와 `l2_approval`을 조합 | `l2_command` JSON v1의 확장 필드와 승인된 waypoint 배열 |
| 구간 출처 | itinerary의 선택 범위 | 같은 Schedule의 양쪽 참가자가 Ack한 Set과 물질화된 itinerary에서 Adapter가 고른 구간 |
| 이동 실행 | Fake FollowPath | 동일한 Fake FollowPath를 B03의 strict MoveTo가 호출 |
| 정지와 교체 | 내부 Action terminal과 센서 정지 | 내부 Action terminal과 센서 정지, Adapter의 외부 Action terminal 및 terminal 뒤 200 ms fresh TF/odom 정지 확인 |

Strict Adapter가 유일한 실행 명령 소유자다. `strict_traffic:=true`, `require_l2_command:=true`, `ownership_db`, 양수 `l2_path_tolerance_m`, 실험용 sim time과 TF pose를 사용한다. 로봇별 navigation은 `l2_fake_execution:=true`, `use_sim_time:=true` 및 로봇별 TF를 사용한다. 그 노드는 MoveTo 한 개를 제공하며 timed Fake FollowPath로만 움직인다. 일반 모드의 기존 MoveTo/Fake 또는 Nav2 연결은 기존 기본값을 따른다. B03은 공통 Action 정의와 ROS 메시지 정의의 변경을 요구하지 않는다.

## `l2_command` v1 확장

`/<robot>/l2_command`는 reliable/volatile `std_msgs/msg/String`이다. `authorize`에는 기존 v1 필드와 함께 `schedule_id` 및 세션 내 로봇별로 증가하는 양의 정수 `command_sequence`가 있어야 한다.

- `booking`, `robot`, `goal_uuid`, `session`, `schedule_id`를 결합한다. `participant`, `plan`, `set_revision`, `itinerary_version`은 음수가 아닌 정수다. `set_revision`은 합의된 Set의 번호이고 `itinerary_version`은 Delay가 반영될 수 있는 관측 버전이다. 동일 Set의 순차 구간은 새 UUID, 증가하는 명령 순번 및 이후의 구간 종점을 사용한다. 이전 Set과 이미 처리한 UUID는 퇴역한다.
- Action과 승인 도착 순서는 바뀔 수 있다. 결합 창은 발급 후 ROS 시간 1초 및 첫 수신 후 monotonic 1초다. Adapter는 나머지 필드와 최초 발급 시각을 보존한 채 약 200 ms마다 현재 승인 메시지를 갱신한다. 마지막 갱신 후 monotonic 750 ms가 지나면 백엔드가 정지한다. `revoke`는 `version`, `session`, `booking`, `robot`, `goal_uuid`, `schedule_id`를 전달하고 해당 UUID를 폐기한다.
- Adapter가 목표와 동일한 경유점의 Schedule 도착 yaw를 MoveTo에 사용한다. backend는 같은 `target`과 구간 종점의 허용 오차를 요구한다. 승인 출발 시각, L1 경로, 정지 waypoint 및 승인된 제자리 회전은 보존한다. 경로 오차는 Fake 백엔드에서 0.10 m다. 이미 지난 XY 이동 구간은 실행을 거부한다. XY가 고정된 구간만 현재 자세가 예정 종점 오차 이내일 때 넘길 수 있다.
- 월시계와 ROS clock, E-stop, TF와 filtered odom, Schedule UUID와 발행자 변화, 구간 이탈을 확인한다. Jazzy의 수신 콜백에서 표본별 발행자 GID를 제공하지 않아 그래프에서 토픽별 단일 발행자와 GID 연속성을 확인한다. 전용 DDS 도메인 내의 신뢰된 노드에 적용하는 규칙이다.
- 교체에서 Adapter는 폐기와 Action 취소 후 결과가 terminal인지 확인한다. 새 TF와 odom에서 최소 200 ms 동안 정지가 확인되어야 새 UUID를 발급한다. 미확정 Action이나 정지는 재출발을 막는다. 일정 변경으로 Schedule 세션이 폐기되면 기존 권한도 폐기한다.

## DB v8 및 A04

Strict Adapter는 DB v8 `rmf_requests`의 유효한 현재 세션 booking과 robot 소유권을 발급 전과 갱신 중에 확인한다. Adapter는 예약을 해제하지 않는다. `rmf_execution_grants`의 1회 최종 XY grant는 기존 direct 모드 전용이다. Strict의 구간별 실행권은 Schedule 승인과 v1 UUID 임대로 판정하며 v8의 direct grant를 소비하지 않는다. B03에서 DB schema/revision 필드를 새로 도입하지 않는다.

A04가 구독하는 `/rosout`에 `APPROVED_MOVE`, `GOAL_ACCEPTED`, `ACTION_RESULT`, `REPLAN_RESUME`, `RMF_PLANNED_WAIT/RESUME`을 로봇별 logger로 발행한다. `ACTION_RESULT`에는 기존 status/success 토큰 뒤에 UUID가 추가된다. backend `BOUND`는 booking, UUID, plan, Set, Schedule의 교차 확인에 사용한다. A04의 취소·해제 판정에는 독립적인 예약 해제 관측이 필요하다.

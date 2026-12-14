# run_20261214T013900Z_IsaacSim01_vehicle_inout_reverse_entry_81d2ce19

## 목적과 조건

- 목적 | 출고를 입고 경로의 역순, 후진 기어로 수행하도록 바꾼다.
- 환경 | Ubuntu 24.04, ROS 2 Jazzy, Isaac Sim 5.1, ROS_DOMAIN_ID=137, branch `feat-vehicle-inout`.
- Git | `f5ebecaf6837577ba3c95032d1f00b52620db7fe`, working tree dirty. 설정 스냅샷과 기준 diff는 `config/`.
- 실행 시각 | 2026-12-14 01:39 UTC.
- 가설 | 출고 경로를 입고 waypoint 배열의 역순으로 만들고 전체를 후진 주행하면 입고 동선을 그대로 돌아 출입구의 원래 위치에 도달한다. 패드 필터는 `Inside` 도달 후 복원한다.

## 변경과 검증 상태

- `VehicleMotion`은 lift별 별도 출고 waypoint/전진 경로 대신 선택된 lift의 입고 경로를 역순으로 사용한다.
- 출고를 리프트 구역 이탈 전후 두 후진 phase로 나누고, 두 번째 phase 전에 패드 접촉 필터와 underside proxy를 복원/제거한다.
- outside heading을 차량 입고 시작 방향인 180도로 맞췄다. lift raised target은 0.15m를 유지한다.
- Isaac Sim 프로세스가 이미 사용 중이라 사용자 세션을 종료하거나 중복 실행하지 않았다. 수정 버전으로 reload하지 않았고, 정적 검사와 PhysX 검증은 **NOT TESTED**다.
- 사용 중이던 이전 세션 로그(`/tmp/vehicle_reverse_bad_heading_20261214.log`, 50,803 bytes, 로컬 전용)에서 잘못된 역방향 제어 원인을 확인했다. 당시 출고 목표가 `(17,-3)`으로 찍혀 있어 entry 역순 적용 전의 코드가 로드되어 있었다. 차체는 `(7.941,4.387)`, yaw `-104.62°`에서 정지했다.
- 추가 원인: 이전 제어식 `_angle_delta(yaw, yaw + pi)`는 절대 이동 heading이 아니라 상대각만 반환하여 모든 역주행에서 `-pi`(서쪽)를 사용했다. 실제 차체 방향이 바뀌어도 controller가 서쪽을 향한다고 가정해 잘못 조향했다. 최신 소스에서 이동 heading을 `yaw + pi`로 수정했다. 이 수정도 PhysX 재검증 전이다.
- 성공 판정 보류: 최종 outside pose, 승강 중 천장 간격, 충돌/기울기, GUI action 및 ROS 응답을 새 버전에서 확인해야 한다.

## 재현

사용 중인 Isaac Sim을 정상 종료하고 `ROS_DOMAIN_ID=137`로 새 장면을 한 번 실행한다. lift_1과 lift_2 각각 입고 후 lift 하강, 출고를 실행한다. 저장할 항목: phase별 pose/yaw/speed 로그, lift joint 위치, 화면, `equip_result` action 응답. 출고는 entry 경로를 역순으로 전 구간 후진하는지 확인한다.

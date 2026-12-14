# run_20261214T011540Z_IsaacSim01_vehicle_inout_exit_revision_5a21c843

## 목적과 조건

- 목적 | 차량 탑재 리프트 최고 위치를 더 낮추고, 출고를 충전소 쪽 90도 후진 경로로 바꾼다.
- 조건 | Ubuntu 24.04, ROS 2 Jazzy, Isaac Sim 5.1, branch `feat-vehicle-inout`, ROS_DOMAIN_ID=137.
- 가설 | 리프트 목표를 0.20m에서 0.15m로 낮추면 간격이 늘어난다. 차량은 패드에서 남쪽으로 직선 후진한 뒤 반경 5m로 서쪽으로 90도 후진하고, 차체가 출구(+X)를 향한 상태로 전진 출고한다.
- 좌표 근거 | `environment_setting_robot1_nav_05_spawn.usda`의 route points: Outside (24,-3), Entrance (20,-3), PreLift1 (-2,2), PreLift2 (9,2); 충전 구역 중심 (-14,-9), dimensions 6×5m.
- 조향 반경 | wheelbase 2.84m, max steering 0.52rad 기준 최소 약 4.96m. 두 역주행 arc 반경은 5.0m.
- 설정 스냅샷 및 전체 diff | `config/`.

## 변경 사항

- lift_1 및 lift_2 공통 upper limit / raised target을 0.15m로 낮췄다.
- lift_1은 `dock → PreLift1 → (-2,1.5)` 직선 후진, 이어서 중심 `(-7,1.5)`의 시계 방향 90도 arc로 `(-7,-3.5)`, 공용 차로 waypoint `(-10,-3.5)`까지 후진한다. 이후 Entrance와 Outside를 향해 전진한다.
- lift_2는 `dock → PreLift2 → (9,1.5)` 직선 후진, 중심 `(4,1.5)`의 시계 방향 90도 arc로 `(4,-3.5)`, 공용 차로 waypoint `(0,-3.5)`까지 후진하고, Entrance와 Outside로 전진한다.
- Motion이 YAML에서 waypoint/arc 시퀀스를 읽게 했고, route checker는 후진 완료 시 차량 heading을 이어서 전진 경로를 계산하도록 갱신했다.
- Isaac Sim이 사용자 GUI 세션에서 실행 중이어서 세션을 건드리거나 중복 실행하지 않았다. 이번 변경은 **NOT TESTED**이며, 장면 reload 후 PhysX/GUI 검증이 필요하다.

## 검증 상태

- 정적 회귀 테스트 | NOT RUN
- 리프트 천장 여유 / 차량 기울기 | NOT TESTED
- 출고 경로 장애물 간격 / lift_1·lift_2 실주행 | NOT TESTED
- ROS action 응답 / GUI 버튼 / 정지 유지 | NOT TESTED

## 재현

Isaac Sim을 완전히 종료한 뒤에만 새 설정을 읽는다. `ROS_DOMAIN_ID=137`로 장비 bridge와 GUI를 실행하고, 각 lift에서 입고 → 상승 → 하강 → 출고를 확인한다. 출차 중 5 simulation-second pose/velocity/phase/progress 진단 로그와 화면을 보존한다. 테스트 전까지 성공으로 판정하지 않는다.

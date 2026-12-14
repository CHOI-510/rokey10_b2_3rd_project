# run_20261214T014918Z_IsaacSim01_vehicle_inout_speed_039a1b77

## 목적과 조건

- 목적 | 차량 입고·출고 속도를 조금 높인다.
- 환경 | Ubuntu 24.04, ROS 2 Jazzy, Isaac Sim 5.1, ROS_DOMAIN_ID=137, branch `feat-vehicle-inout`.
- 가설 | 최고속도 12.5%, 가속도 14.3%, 감속도 18.2% 인상으로 주행 시간을 줄이면서 출발과 정지를 제어한다.
- 설정 스냅샷·diff | `config/`.

## 변경 및 판정

- `max_speed_mps`: 0.8 → 0.9 m/s.
- `acceleration_mps2`: 0.35 → 0.4 m/s².
- `deceleration_mps2`: 0.55 → 0.65 m/s².
- PhysX 속도·제동거리·승차 안정성: **NOT TESTED**. Isaac이 이전 설정으로 실행 중이므로 종료 후 재시작해 적용해야 한다.

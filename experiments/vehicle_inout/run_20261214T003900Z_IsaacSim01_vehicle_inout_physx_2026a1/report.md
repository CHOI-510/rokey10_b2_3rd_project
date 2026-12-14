# run_20261214T003900Z_IsaacSim01_vehicle_inout_physx_2026a1

## 목적과 조건

- 목적 | 8 mm 바닥 간격 리프트 설정에서 Sonata 입고, 차량 탑재 승·하강, 출고 경로 검증
- 조건 | Ubuntu 24.04, ROS 2 Jazzy, Isaac Sim 5.1, ROS_DOMAIN_ID=137, headless PhysX, robot1, RTX LiDAR 미사용
- 가설 | 하강 패드가 바닥에 가까우면 차량이 패드 위로 진입하고, 기존 접촉을 유지한 상태로 리프트 승강 후 출고할 수 있다.
- 실행 시간 | 2026-12-14 00:39–00:43 UTC 추정 (Kit 로그 타임스탬프 기준; 정확한 wall time 미보존)
- Git | `feat-vehicle-inout`, `f5ebecaf`, dirty working tree; 설정 및 코드 스냅샷과 diff는 `config/`
- 재현 명령 | `ROS_DOMAIN_ID=137 isaacpjt/repair_shop/run_isaac.sh --headless --robots robot1 --play-on-start` 후 car_1 `enter lift_1`, lift_1 `raise`, `lower`, car_1 `exit parking_1`

## 결과

- 입고 | **성공**. 차량 완료 포즈 `x=-2.004 m, y=7.037 m, yaw=88.96°`.
- lift_1 차량 탑재 상태 승강 | ROS EquipmentTask `raise`, `lower` 모두 `ok`. 측정 q: 상승 `0.1951 m` / 목표 `0.2000 m`, 하강 `-1.1358 m` / 목표 `-1.1358 m`.
- 출고 | **실패**. `exit parking_1`은 phase 시작 후 equipment bridge 120초 wall timeout으로 `success=false`; Isaac 완료 응답 및 마지막 차량 pose를 얻지 못했다.
- 로그에서 차량 기울기, 리프트 이동 중 차체 pose/속도, exit route의 실제 진행률은 측정되지 않았다. 진단 로그 출력은 이후 실행을 위해 `VehicleMotion`에 추가했으나, 이 실행에서는 추가 계측 전이라 소급할 수 없다.
- 별도 진단 재실행 | `run_isaac.sh --headless --robots robot1 --play-on-start`가 ROS2 bridge를 시작했으나 장면 초기화 완료 로그 없이 3분 이상 진행되어 종료했다. 해당 로그만으로 원인을 판정할 수 없다.

## 아티팩트와 제한

- 원본 Physics 로그: `/tmp/vehicle_entry_lowpads_20261214.log` (48,850 bytes, 로컬 전용)
- 최초 예외 로그: `/tmp/vehicle_entry_debug_20261214.log` (49,141 bytes, 로컬 전용)
- 재시작 진단 로그: `/tmp/vehicle_motion_diag_20261214.log` (45,594 bytes, 로컬 전용)
- 로그 파일은 IsaacSim01의 `/tmp`에 있으며 다른 시스템에서 공유되지 않는다. 아직 저장소/공유 저장소에 업로드하지 않았다.
- lift_2 차량 cycle, 차량 pose 안정성 및 기울기, 출차, 동작 중 정지, 관제 GUI는 **NOT TESTED**.

## 판정

최종 성공 기준 미달. 입고 및 lift_1 ROS 승·하강은 확인했지만 출고 응답이 실패했고 차량 pose 측정이 없어 전체 기능 완료로 판정하지 않는다. 다음 실행에서는 5 simulation-second 간격의 pose, velocity, route phase, progress 로그를 확보하고 exit timeout 시점의 장애물 접촉 여부를 확인한다. timeout 증가만으로 수정하지 않는다.

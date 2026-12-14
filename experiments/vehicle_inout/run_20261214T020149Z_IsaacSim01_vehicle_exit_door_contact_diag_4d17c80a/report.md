# run_20261214T020149Z_IsaacSim01_vehicle_exit_door_contact_diag_4d17c80a

## 목적과 조건

- 목적 | 출구 부근에서 차량이 진행하지 않는 실제 접촉체를 PhysX에서 식별한다.
- 환경 | Ubuntu 24.04, ROS 2 Jazzy, Isaac Sim 5.1, ROS_DOMAIN_ID=137, `feat-vehicle-inout`.
- 원인 가설 | 차체에 접촉 보고를 활성화하고 명령 속도와 실제 속도가 일정 시간 불일치할 때 접촉 Prim 경로를 기록하면 출구 장애물을 직접 확인할 수 있다.
- 설정 스냅샷·diff | `config/`.

## 기존 관측과 변경

- 보존 로그 `/tmp/vehicle_exit_door_stall_20261214.log` (62,486 bytes, 로컬 전용)에서 `car_1`이 `(21.420, -3.001)`에 있을 때 `speed_cmd=0.9 m/s`, 실제 속도 0으로 반복 기록됐다. 이후 stop 요청이 기록됐다.
- 기존 로그에는 접촉체 이름이 없어 벽, 문, 바닥 또는 다른 물체 중 무엇이 막았는지 확정할 수 없다.
- 최신 코드에서 Sonata에 `PhysxContactReportAPI`를 적용하고, 실제 속도가 0.08 m/s 미만인데 명령 속도가 0.3 m/s 이상으로 1 simulation-second 지속되면 접촉 Prim을 로그로 남기도록 추가했다. 충돌체를 제외하거나 제거하지 않는다.
- Isaac Sim이 이전 코드로 실행 중이라 변경은 **NOT TESTED**. 정상 종료 후 재시작하여 출고를 재현해야 한다.

## 판정

아직 물리 원인 수정 완료로 판정하지 않는다. 다음 실행 로그에서 `[vehicle] stall ... contacts=[...]`를 확인한 뒤 해당 충돌체와 출고 통로를 비교해 최소한의 기하 변경을 결정한다.

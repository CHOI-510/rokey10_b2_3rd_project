# Vehicle 2 exit stall and contact diagnostic

## 목적 및 조건

- car_1과 car_2의 출구 통과 차이를 기록하고 car_2 정지 접촉체를 식별한다.
- Ubuntu 24.04, ROS 2 Jazzy, Isaac Sim 5.1, ROS_DOMAIN_ID=137, branch `feat-vehicle-inout`.
- Isaac Sim은 기존 실행 프로세스를 그대로 두고 관제에서 car_1, car_2 출고를 수행했다. 실행 중 프로세스가 로드한 코드는 이 기록 시점의 작업 트리보다 이전 버전이다.

## 결과

- car_1은 `(23.998, -3.000) m`, yaw `-179.97°`에서 exit complete/ok를 기록했다.
- car_2는 `(21.420, 약 -2.999) m`에서 명령 속도 `0.900 m/s`, 실제 속도 약 `0 m/s`로 정지했다.
- 활성 프로세스의 접촉체 조회는 NumPy 배열을 불리언으로 평가해 `ValueError`를 반복했다. 코드에서 `or []`를 명시적 `None` 확인으로 바꿨다.
- 실제 접촉체와 물리적 근본 원인은 아직 확인되지 않았다. 차량 충돌이나 통로를 변경하지 않았다.

## 상태 및 재현

- 진단 수정: NOT TESTED (현재 Isaac 프로세스가 수정 전 코드를 로드함).
- 실제 물리 수정/차량 2 출구 통과: NOT TESTED.
- 사용자 재현: 프로세스 종료 후 Isaac을 ROS_DOMAIN_ID=137로 다시 실행하고 차량 2 출고. 로그에서 `[vehicle] stall ... contacts=[...]` 확인.
- 샘플: 각 차량 최종 위치 1개. 시간 기반 CSV는 로그상 샘플링 간격 약 0.5 s이며, car_2 접촉 이름은 조회 오류로 N/A.

## 증거 및 제한

- 원본 로그: `/tmp/vehicle2_exit_stall_20261214.log` (로컬 전용, 94,088 bytes 시점 복사).
- 설정 스냅샷 및 작업 diff: `config/`.
- 현재 실행 환경을 재시작할 수 없어 접촉체 식별 또는 수정 검증을 완료하지 못했다.

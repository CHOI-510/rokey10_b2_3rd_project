# run_20261212T171252205261Z_jeong-xps_move_to_fault_6efbeea2

## 목적과 조건

- 목적 | 장애별 실제 Jazzy Action 복구 및 CPU 회귀
- 가설 | N/A
- 구성 | CPU Fake Nav2, synthetic clock/sensors, domain 158 localhost, one sample per condition
- 관련 이슈 | #30
- Git | agent/four-robot-bringup / 0e7a0c14ece8fb21ddcf1df5f83f4bbbeafeae62
- 환경 | jeong-xps · Linux-7.0.0-44-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
bash -c 'source /opt/ros/jazzy/setup.bash && source /tmp/repair-spawn-action-install/local_setup.bash && export PYTHONPATH="$PWD/repair_common:$PWD/repair_navigation:$PWD/isaacpjt/repair_shop:$PYTHONPATH" && python3 -m pytest -q repair_bringup/test/test_spawn_bringup.py repair_navigation/test repair_common/test/test_config.py isaacpjt/repair_shop/test && python3 -m py_compile repair_navigation/repair_navigation/drive_gate.py repair_navigation/test/runtime/move_to_sensor_fault.py && git diff --check && for fault in imu wheel ekf clock heartbeat restart; do python3 repair_navigation/test/runtime/move_to_sensor_fault.py delay "$fault" || exit; done && python3 repair_navigation/test/runtime/move_to_sensor_fault.py reject imu'
```

- 시작 / 종료 | 2026-12-12T17:12:52.254274+00:00 / 2026-12-12T17:13:33.558480+00:00
- 명령 종료 결과 | PASS (0)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | 없음

## 해석과 재현

[실행 명령](commands.sh)과 메타데이터의 환경을 사용한다.
명령 종료 결과를 기준으로 표시했다. 검증 기준별 판정, 원인, 미측정 지표,
이전 Run과의 비교는 실행 담당자가 실제 로그와 측정에 근거해 보완한다.

![실측 그래프](figures/measurements.png)

## 판정과 측정 기준

Jazzy DDS에서 실제 MoveTo와 Fake Nav2 Action을 연결했다. 통과 기준은
상위 ABORTED, 하위 취소 요청, 목표 종료 전 재요청 및 비영 명령 차단,
종료 확인 후 새 목표 수락이다. action_metrics.csv가 있는 실행에서는
조건당 한 표본을 합성 장애 시작에서 최초 0 Twist 수신까지 wall monotonic
초로 기록했다. 개별 상태는 ROS GoalStatus 번호다. 원래 출력 및 종료 시
진단은 logs/stdout-stderr.log, 설정과 실행 명령은 config/와 commands.sh에
있다. 실물 감속, 정지 거리, Isaac 성능과 관제 전체 연동은 NOT TESTED다.

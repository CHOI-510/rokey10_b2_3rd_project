# 두 로봇 주행 설정 복원 확인

- 목적: 차체 내부 LiDAR 제외 기능을 유지하고 robot1·robot2 주행 당시 Nav2 설정을 복원해 짧은 주행을 확인한다.
- 조건: Isaac Sim 물리, ROS Jazzy/FastDDS, 도메인 138, robot1과 robot2 동시 활성화, 작업자 보행 비활성. 두 MoveTo 목표는 각 초기 위치에서 북쪽으로 1m이며 순차 실행했다. 관제 DB와 로봇팔 작업은 사용하지 않았다.
- 비교 근거: `/tmp/robot1_controller_actual.yaml`, `/tmp/robot2_controller_actual.yaml`의 20:15 실제 덤프와 `/tmp/nav2_validated_forward_20261217_201914.yaml` 백업을 대조했다. 복원 파일은 백업과 바이트 단위로 일치한다. 덤프의 두 로봇 모두 vx_min -0.4m/s, vy_max 0.6m/s, PathAngle 2.2, PreferForward 2.0, Nav2 xy 허용 오차 0.055m다. 차체 내부 필터와 다중 로봇 코드는 변경하지 않았다.
- 결과: 두 실행 중 controller의 위 다섯 값이 모두 일치했다. robot1과 robot2 MoveTo 각각 `SUCCEEDED`, success=true. 로그의 연속 1초 정밀 정차는 각각 0.075m/-0.025rad 및 0.077m/-0.021rad다. robot1 초기 기동 시 scan TF 미준비 오류 한 건이 있었으나 이후 ICP가 실행되고 주행이 완료됐다. 프로세스 종료 코드 0.
- 한계: 동시에 노드를 띄웠으나 실제 두 주행은 순차 실행했다. 장애물 투입·회피 후 재개 및 장거리 경로는 이번 복원 시험에서 NOT TESTED. 카메라 감속, 실제 로봇, 공구 운반은 NOT TESTED.
- 재현: [commands.sh](commands.sh)의 recorder 명령을 사용한다. 먼저 이 디렉터리의 [dual_restore_trial.sh](dual_restore_trial.sh), [dual_restore_probe.py](dual_restore_probe.py)를 각각 `/tmp/dual_restore_trial.sh`, `/tmp/dual_restore_probe.py`로 복사한다. 목표는 그 실행에서 수신한 각 로봇의 초기 ground-truth pose를 기준으로 정한다.
- 증거: 이 호스트의 `/tmp/dual_restore_runs/dual_drive_restore/run_20261217T115348646170Z_IsaacSim16_dual_drive_restore_e9edd700/`에 원 stdout/stderr, 각 로봇 Nav2 로그, Isaac 로그, 실제 파라미터 덤프, wall/sim 시간과 ground-truth pose CSV, 설정 스냅샷과 dirty diff가 있다. 전체 약 6.5MB. 로컬 임시 경로이므로 다른 호스트에 공유되지 않으며 `cat` 또는 CSV 도구로 열 수 있다. Git SHA, 환경, 시작·종료 시각은 metadata 참조.

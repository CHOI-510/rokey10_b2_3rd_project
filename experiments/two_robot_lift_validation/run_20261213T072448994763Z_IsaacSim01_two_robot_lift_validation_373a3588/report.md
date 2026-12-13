# run_20261213T072448994763Z_IsaacSim01_two_robot_lift_validation_373a3588

## 목적과 조건

- 목적 | robot1·robot2 scan·odom·cmd_vel 및 리프트 ROS 검증, 300초 Play 감시
- 가설 | 각 로봇 scan/odom/control endpoint가 유지되고 양 리프트 raise/lower가 ok이며 두 scan이 300초 지속된다
- 구성 | ROS_DOMAIN_ID=137; monitor timer starts after first scan from both robots; zero Twist only; four serial lift commands
- 관련 이슈 | #22
- Git | fix-22-lift-car-contact / 08ae5a00fd913befec05158b29ee7f1b3d0349db
- 환경 | IsaacSim01 · Linux-6.14.0-27-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
bash -lc 'source /opt/ros/jazzy/setup.bash; export ROS_DOMAIN_ID=137; python3 tools/experiment/monitor_isaac_two_robot.py --duration 300'
```

- 시작 / 종료 | 2026-12-13T07:24:49.022094+00:00 / 2026-12-13T07:26:14.866229+00:00
- 명령 종료 결과 | FAIL (-2)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | 없음

## 해석과 재현

[실행 명령](commands.sh)과 메타데이터의 환경을 사용한다.
명령 종료 결과를 기준으로 표시했다. 검증 기준별 판정, 원인, 미측정 지표,
이전 Run과의 비교는 실행 담당자가 실제 로그와 측정에 근거해 보완한다.

![실측 그래프](figures/measurements.png)

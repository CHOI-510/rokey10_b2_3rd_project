# run_20261213T072639708141Z_IsaacSim01_two_robot_lift_validation_58ac102f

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

- 시작 / 종료 | 2026-12-13T07:26:39.741770+00:00 / 2026-12-13T07:31:40.718682+00:00
- 명령 종료 결과 | PASS (0)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | 없음

## 해석과 재현

실제 Play 상태 300.10 s 동안 robot1·2 각각 scan 1,696건, odom 10,176건,
drive_mode 1,369건을 받았다. cmd_vel subscriber는 두 토픽에서 각각 1개였고
zero Twist를 보냈다. 양 리프트 raise/lower 네 명령은 모두 `ok`; 종료 q는
lift_1·2 모두 -0.9438 m, 상승 q는 각각 0.1951 m·0.1993 m였다.
scan의 벽시계 평균은 약 5.65 Hz(각 1,696/300.10)였다. 자세 변화는 거의 없었다.
수동 주행, GUI 버튼, PhysX 접촉 pair 계측은 NOT TESTED. 측정 원본은
`measurements.csv`, 요약은 `topic_summary.json`, Isaac 로그는
`logs/run_sim.log`다.

![실측 그래프](figures/measurements.png)

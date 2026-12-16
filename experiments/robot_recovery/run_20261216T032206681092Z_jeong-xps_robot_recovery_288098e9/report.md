# run_20261216T032206681092Z_jeong-xps_robot_recovery_288098e9

## 목적과 조건

- 목적 | 최종 ROS 2 workspace 전체 빌드
- 가설 | RobotRecovery ROS service type과 control/GUI 패키지가 함께 빌드된다
- 구성 | ROS 2 Jazzy; colcon workspace /tmp/repair-robot-recovery; domain 142 미사용
- 관련 이슈 | N/A
- Git | feat-robot-recovery / ad9b8a80c00acf71cba700482e6f027b03735c56
- 환경 | jeong-xps · Linux-7.0.0-44-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
colcon build --event-handlers console_direct+
```

- 시작 / 종료 | 2026-12-16T03:22:06.731119+00:00 / 2026-12-16T03:22:19.712874+00:00
- 명령 종료 결과 | PASS (0)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | 없음

## 해석과 재현

[실행 명령](commands.sh)과 메타데이터의 환경을 사용한다. 11개 패키지 빌드 PASS,
종료 코드 0이다. `RobotRecovery.srv` 생성/타입 지원 코드도 함께 빌드됐다. DDS 및
ROS domain은 사용하지 않았다. 변경 source snapshot과 baseline diff는 [config](config/)
및 [config.diff](config.diff)에 있다.

실제 fleet adapter·Isaac·실로봇 검증은 NOT TESTED. 이 workspace build는 source
컴파일/설치만 검증하며 주행 제어 성공을 의미하지 않는다.

![실측 그래프](figures/measurements.png)

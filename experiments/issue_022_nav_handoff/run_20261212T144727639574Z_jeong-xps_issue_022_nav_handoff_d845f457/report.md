# run_20261212T144727639574Z_jeong-xps_issue_022_nav_handoff_d845f457

## 목적과 조건

- 목적 | P0 overlay build freshness and package registration
- 가설 | standard symlink build succeeds on P0 source and built overlay resolves core project packages
- 구성 | ROS Jazzy; workspace full colcon symlink build; CPU only; no Isaac/physics
- 관련 이슈 | #30
- Git | fix/pr30-navigation-stabilization / dd374b1f97e55c799800addddf0564257aa23301
- 환경 | jeong-xps · Linux-7.0.0-44-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
bash -c 'source /opt/ros/jazzy/setup.bash && cd /home/eunjeong/3rd_project_ws && colcon build --symlink-install && source install/setup.bash && ros2 pkg prefix repair_control && ros2 pkg prefix repair_navigation && ros2 pkg prefix repair_bringup'
```

- 시작 / 종료 | 2026-12-12T14:47:27.670153+00:00 / 2026-12-12T14:47:40.158458+00:00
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

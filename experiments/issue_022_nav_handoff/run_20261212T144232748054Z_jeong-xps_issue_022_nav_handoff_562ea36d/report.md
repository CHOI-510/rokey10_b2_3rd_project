# run_20261212T144232748054Z_jeong-xps_issue_022_nav_handoff_562ea36d

## 목적과 조건

- 목적 | P0 rebuilt overlay isolated localhost fake smoke final
- 가설 | 최근 P0 코드를 빌드한 overlay가 ROS domain 156 localhost 격리와 writable ROS log dir에서 fake_all smoke를 통과한다
- 구성 | ROS Jazzy+workspace overlay sourced in same shell; ROS_DOMAIN_ID=156; ROS_LOCALHOST_ONLY=1; temporary Fast DDS LOCAL profile; ROS_LOG_DIR=/tmp; no Isaac/physics
- 관련 이슈 | #30
- Git | fix/pr30-navigation-stabilization / dd374b1f97e55c799800addddf0564257aa23301
- 환경 | jeong-xps · Linux-7.0.0-44-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
bash -c 'source /opt/ros/jazzy/setup.bash && source /home/eunjeong/3rd_project_ws/install/setup.bash && export ROS_DOMAIN_ID=156 ROS_LOCALHOST_ONLY=1 FASTRTPS_DEFAULT_PROFILES_FILE=/tmp/repair_pr30_localhost.xml ROS_LOG_DIR=/tmp/repair_pr30_roslogs REPAIR_SMOKE_DIR=/tmp/repair_pr30_smoke_final && ros2 pkg prefix repair_bringup && ./test.sh --smoke'
```

- 시작 / 종료 | 2026-12-12T14:42:32.773428+00:00 / 2026-12-12T14:43:11.363452+00:00
- 명령 종료 결과 | FAIL (2)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | 없음

## 해석과 재현

[실행 명령](commands.sh)과 메타데이터의 환경을 사용한다.
명령 종료 결과를 기준으로 표시했다. 검증 기준별 판정, 원인, 미측정 지표,
이전 Run과의 비교는 실행 담당자가 실제 로그와 측정에 근거해 보완한다.

![실측 그래프](figures/measurements.png)

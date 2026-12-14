# run_20261214T043211766245Z_jeong-xps_issue_035_physical_grasp_0a9926a5

## 목적과 조건

- 목적 | 관제 팔 명령 CPU 회귀
- 가설 | 기본 attach와 물리 대역의 왕복·실패·취소가 명령 계약을 지킨다
- 구성 | ROS Jazzy 및 소스 repair_common 경로, Isaac/팔/접촉 대역, CPU 전용
- 관련 이슈 | 35
- Git | feat/physical-grasp-integration / dd8254e1ead389206d550f3731aa695adfd0bef5
- 환경 | jeong-xps · Linux-7.0.0-44-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
bash -c 'source /opt/ros/jazzy/setup.bash && export PYTHONPATH="$PWD/repair_common:${PYTHONPATH:-}" && python3 --version && python3 -m pytest -q repair_bringup/test/test_spawn_bringup.py && bash test.sh'
```

- 시작 / 종료 | 2026-12-14T04:32:11.864530+00:00 / 2026-12-14T04:32:39.894960+00:00
- 명령 종료 결과 | PASS (0)
- 원본 로그 | `/home/eunjeong/repair_pr_integration/physical-grasp-integration/experiments/issue_035_physical_grasp/run_20261214T043211766245Z_jeong-xps_issue_035_physical_grasp_0a9926a5/logs/stdout-stderr.log` (317 bytes, 개발 노트북 로컬)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | 없음

## 해석과 재현

- bringup 24 통과, 단위 107 통과. 기본 attach의 순간이동·해제와 물리 대역의 동일 스패너 전달·이동 중 유실·파지 실패·놓기 실패·취소를 검사했다. 이전 실행에 소스 repair_common 경로를 추가해 재실행했다.
- 벽시계 28.03 s. 시스템 표본은 [CSV](resources.csv)에 기록했다.
- 실제 파지력, 위치 오차, 주행 중 미끄러짐, PhysX 주행·접촉, 픽셀 영상은 NOT TESTED.
- [재현 명령](commands.sh), [설정](config/sim_config.yaml), [작업 diff](source.diff).

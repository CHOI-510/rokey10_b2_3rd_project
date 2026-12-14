# run_20261214T045322122982Z_jeong-xps_issue_040_held_grasp_5191f2e7

## 목적과 조건

- 목적 | 두 로봇 PICK, 그리퍼 유지, PLACE 및 실행 구간 중첩
- 가설 | 같은 명령 ID를 가진 두 로봇의 파지 상태와 응답이 독립적이다
- 구성 | ROS Jazzy CPU/Fake, Isaac Sim 및 PhysX 미실행
- 관련 이슈 | 40
- Git | verify/pr40-dual-physical-grasp / 36bbde4de109f71ee35f74bad30f44ad13fc08a2
- 환경 | jeong-xps · Linux-7.0.0-44-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
bash -c 'source /opt/ros/jazzy/setup.bash && export PYTHONPATH="$PWD/repair_common:${PYTHONPATH:-}" && python3 --version && python3 -m compileall -q isaacpjt/repair_shop && python3 -m pytest -q repair_bringup/test/test_spawn_bringup.py && bash test.sh'
```

- 시작 / 종료 | 2026-12-14T04:53:22.188547+00:00 / 2026-12-14T04:53:50.190613+00:00
- 명령 종료 결과 | PASS (0)
- 원본 로그 | `/home/eunjeong/repair_pr_integration/physical-grasp-integration/experiments/issue_040_held_grasp/run_20261214T045322122982Z_jeong-xps_issue_040_held_grasp_5191f2e7/logs/stdout-stderr.log` (317 bytes, 개발 노트북 로컬)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | 없음

## 해석과 재현

- bringup 26 통과, 기본 단위 107 통과. 장면·팔 대역으로 로봇별 동일 ID 요청 분리, 파지→유지→놓기, 잘못된 품목 거절을 확인했다.
- Isaac Sim GPU, 실제 충돌 여유, 파지력, 실제 주행 중 유지 및 물리 E2E는 NOT TESTED.
- PICK 중첩 0.200 s (Fake 시간), 0.000052 s (테스트 벽시계). [명령별 시간](fake_arm_timing.json).
- PLACE 중첩 0.700 s (Fake 시간), 0.000463 s (테스트 벽시계). [명령별 시간](fake_arm_timing.json).
- [검증 소스 diff](source.diff).
- 벽시계 28.00 s. [실행 명령](commands.sh), [시스템 표본](resources.csv).

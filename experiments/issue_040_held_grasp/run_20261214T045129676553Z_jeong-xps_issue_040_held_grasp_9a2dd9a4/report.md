# run_20261214T045129676553Z_jeong-xps_issue_040_held_grasp_9a2dd9a4

## 목적과 조건

- 목적 | N/A
- 가설 | N/A
- 구성 | CPU/Fake, 샌드박스, Isaac 미실행
- 관련 이슈 | 40
- Git | verify/pr40-dual-physical-grasp / 36bbde4de109f71ee35f74bad30f44ad13fc08a2
- 환경 | jeong-xps · Linux-7.0.0-44-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
python3 -m pytest -q repair_bringup/test/test_spawn_bringup.py
```

- 시작 / 종료 | 2026-12-14T04:51:29.746465+00:00 / 2026-12-14T04:51:36.290819+00:00
- 명령 종료 결과 | FAIL (1)
- 원본 로그 | `/home/eunjeong/repair_pr_integration/physical-grasp-integration/experiments/issue_040_held_grasp/run_20261214T045129676553Z_jeong-xps_issue_040_held_grasp_9a2dd9a4/logs/stdout-stderr.log` (7770 bytes, 개발 노트북 로컬)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | 없음

## 해석과 재현

- bringup 25 통과, 1 실패. CPU 대역이 robot2 복제 후의 prim 값을 제공하지 않아 physics_error로 종료했다. 실제 복제 경로와 동일하게 대역에 prim을 설정했다.
- Isaac Sim GPU, 실제 충돌 여유, 파지력, 실제 주행 중 유지 및 물리 E2E는 NOT TESTED.
- 이 중간 실행의 정확한 dirty diff는 NOT RECOVERABLE. 실행 시 설정과 원본 로그는 보존했다.
- 벽시계 6.54 s. [실행 명령](commands.sh), [시스템 표본](resources.csv).

# run_20261214T043143814585Z_jeong-xps_issue_035_physical_grasp_fd7b7c78

## 목적과 조건

- 목적 | 관제 팔 명령 CPU 회귀
- 가설 | 기본 attach와 물리 대역의 왕복·실패·취소가 명령 계약을 지킨다
- 구성 | ROS Jazzy launch imports, Isaac/팔/접촉 대역, CPU 전용
- 관련 이슈 | 35
- Git | feat/physical-grasp-integration / dd8254e1ead389206d550f3731aa695adfd0bef5
- 환경 | jeong-xps · Linux-7.0.0-44-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
bash -c 'python3 --version && python3 -m pytest -q repair_bringup/test/test_spawn_bringup.py && bash test.sh'
```

- 시작 / 종료 | 2026-12-14T04:31:43.901853+00:00 / 2026-12-14T04:31:49.585089+00:00
- 명령 종료 결과 | FAIL (1)
- 원본 로그 | `/home/eunjeong/repair_pr_integration/physical-grasp-integration/experiments/issue_035_physical_grasp/run_20261214T043143814585Z_jeong-xps_issue_035_physical_grasp_fd7b7c78/logs/stdout-stderr.log` (19,312 bytes, 개발 노트북 로컬)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | 없음

## 해석과 재현

- bringup 15 통과, 9 실패. 새 팔 검사는 전부 통과했다. 기존 테스트에서 소스 repair_common 경로가 빠져 config_loader를 가져오지 못했다. 단위 스위트는 실행되지 않았다.
- 벽시계 5.68 s. 시스템 표본은 [CSV](resources.csv)에 기록했다.
- 실제 파지력, 위치 오차, 주행 중 미끄러짐, PhysX 주행·접촉, 픽셀 영상은 NOT TESTED.
- [재현 명령](commands.sh), [설정](config/sim_config.yaml), [작업 diff](source.diff).

# run_20261212T080200026387Z_IsaacSim01_issue_026_rmf_backend_4cb77d94

## 목적과 조건

- 목적 | fsm · rmf Fake 통합 (소환 · 복귀 · 비상정지)
- 가설 | N/A
- 구성 | docker --network none, RMF 2.7.2, Fake robot1, domain 141, wall time
- 관련 이슈 | #26
- Git | feat-26-rmf-level1 / 908e88130dc70ef3e2b53c9cdd56e1a8024026df
- 환경 | IsaacSim01 · Linux-6.14.0-27-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
bash -c '/home/rokey/repair_rmf_ws/src/repair_rmf/scripts/verify_control_backend.sh /home/rokey/repair_rmf_ws/worktrees/feat-26 /home/rokey/repair_rmf_ws/runtime/e2e2 rmf-alpha-ugvdfzfu:jazzy'
```

- 시작 / 종료 | 2026-12-12T08:02:00.140532+00:00 / 2026-12-12T08:03:18.301634+00:00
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

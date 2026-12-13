# run_20261212T075853841187Z_IsaacSim01_issue_026_rmf_backend_f43eb069

## 목적과 조건

- 목적 | RMF 없는 호스트의 기본 fsm 회귀
- 가설 | N/A
- 구성 | host Jazzy, RMF 미설치, Fake 4대, domain 141 localhost
- 관련 이슈 | #26
- Git | feat-26-rmf-level1 / 908e88130dc70ef3e2b53c9cdd56e1a8024026df
- 환경 | IsaacSim01 · Linux-6.14.0-27-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
bash -c 'set -e; colcon --log-base /home/rokey/repair_rmf_ws/runtime/coop/log build --base-paths /home/rokey/repair_rmf_ws/worktrees/feat-26 --build-base /home/rokey/repair_rmf_ws/runtime/coop/build --install-base /home/rokey/repair_rmf_ws/runtime/coop/install >/dev/null; source /home/rokey/repair_rmf_ws/runtime/coop/install/setup.bash; source /home/rokey/repair_rmf_ws/src/repair_rmf/scripts/env_poc.sh; REPAIR_SMOKE_DIR=/home/rokey/repair_rmf_ws/runtime/smoke timeout 420 ./test.sh --smoke'
```

- 시작 / 종료 | 2026-12-12T07:58:53.957539+00:00 / 2026-12-12T08:01:03.367152+00:00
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

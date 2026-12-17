# run_20261217T103425891702Z_IsaacSim01_isaac_sim_a7a7b51b

## 목적과 조건

- 목적 | 최신 main 변경 전 회귀 비교
- 가설 | N/A
- 구성 | 동일 호스트, 독립 작업 공간, 변경 전 main
- 관련 이슈 | N/A
- Git |  / 4b41b967e5ebd308a664becc5f344fdb48059f30
- 환경 | IsaacSim01 · Linux-6.14.0-27-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
./test.sh
```

- 시작 / 종료 | 2026-12-17T10:34:25.975844+00:00 / 2026-12-17T10:34:50.186710+00:00
- 명령 종료 결과 | FAIL (1)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | 그래프 생성: numpy.core.multiarray failed to import

## 해석과 재현

[실행 명령](commands.sh)과 메타데이터의 환경을 사용한다.
명령 종료 결과를 기준으로 표시했다. 검증 기준별 판정, 원인, 미측정 지표,
이전 Run과의 비교는 실행 담당자가 실제 로그와 측정에 근거해 보완한다.

변경 전 원격 main 비교: 286 passed, 5 failed, 1 skipped. 변경 후와 실패 항목이 같다. 물리 및 렌더링은 NOT TESTED. 그래프 생성은 NumPy/matplotlib 바이너리 불일치로 실패했다.

원본 로그는 이 호스트의 /tmp/repair-shop-lines-worktree/experiments/isaac_sim/run_20261217T103425891702Z_IsaacSim01_isaac_sim_a7a7b51b/logs 에 보관하며 다른 호스트에서 공유된다고 가정하지 않는다.

# run_20261217T103346565885Z_IsaacSim01_isaac_sim_33addbe9

## 목적과 조건

- 목적 | 최신 main 차량 유도선 배치 검사
- 가설 | N/A
- 구성 | 기본 USD, Isaac 물리 미실행
- 관련 이슈 | N/A
- Git | feat-vehicle-floor-guides / 4b41b967e5ebd308a664becc5f344fdb48059f30
- 환경 | IsaacSim01 · Linux-6.14.0-27-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
env PYTHONPATH=/home/rokey/isaacsim/extscache/omni.usd.libs-1.0.1+69cbf6ad.lx64.r.cp311 LD_LIBRARY_PATH=/home/rokey/isaacsim/extscache/omni.usd.libs-1.0.1+69cbf6ad.lx64.r.cp311/bin /home/rokey/isaacsim/python.sh tools/layout/check_shop.py
```

- 시작 / 종료 | 2026-12-17T10:33:46.609795+00:00 / 2026-12-17T10:34:49.754516+00:00
- 명령 종료 결과 | FAIL (1)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | 그래프 생성: numpy.core.multiarray failed to import

## 해석과 재현

[실행 명령](commands.sh)과 메타데이터의 환경을 사용한다.
명령 종료 결과를 기준으로 표시했다. 검증 기준별 판정, 원인, 미측정 지표,
이전 Run과의 비교는 실행 담당자가 실제 로그와 측정에 근거해 보완한다.

기본 장면 배치 검사에서 coop_stage_leader 및 coop_stage_follower 장애물 이격 2건이 실패했다. 이 검사는 유도선이 생성되는 spawn 경로를 실행하지 않는다. 물리 및 렌더링은 NOT TESTED. 그래프 생성은 NumPy/matplotlib 바이너리 불일치로 실패했다.

원본 로그는 이 호스트의 /tmp/repair-shop-lines-worktree/experiments/isaac_sim/run_20261217T103346565885Z_IsaacSim01_isaac_sim_33addbe9/logs 에 보관하며 다른 호스트에서 공유된다고 가정하지 않는다.

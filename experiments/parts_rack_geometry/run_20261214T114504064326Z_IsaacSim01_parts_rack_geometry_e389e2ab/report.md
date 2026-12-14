# run_20261214T114504064326Z_IsaacSim01_parts_rack_geometry_e389e2ab

## 목적과 조건

- 목적 | 저장된 재고 선반 USD 사후 검증
- 가설 | 수정된 source USD를 다시 열어 96개 box, 0.14m XYZ, 0.42m shelf depth, flush 접근면 및 forklift 미생성을 확인한다
- 구성 | Isaac Sim 5.1 USD offline stage validation only; no SimulationApp; forklift prim must be absent
- 관련 이슈 | N/A
- Git | feat/forklift-prismatic / dd8254e1ead389206d550f3731aa695adfd0bef5
- 환경 | IsaacSim01 · Linux-6.14.0-27-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
env PYTHONPATH=/home/rokey/isaacsim/extscache/omni.usd.libs-1.0.1+69cbf6ad.lx64.r.cp311 LD_LIBRARY_PATH=/home/rokey/isaacsim/extscache/omni.usd.libs-1.0.1+69cbf6ad.lx64.r.cp311/bin /home/rokey/isaacsim/python.sh experiments/parts_rack_geometry/configure_parts_rack.py
```

- 시작 / 종료 | 2026-12-14T11:45:04.097995+00:00 / 2026-12-14T11:45:04.284354+00:00
- 명령 종료 결과 | PASS (0)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | 그래프 생성: numpy.core.multiarray failed to import

## 해석과 재현

[실행 명령](commands.sh)과 메타데이터의 환경을 사용한다.
명령 종료 결과를 기준으로 표시했다. 검증 기준별 판정, 원인, 미측정 지표,
이전 Run과의 비교는 실행 담당자가 실제 로그와 측정에 근거해 보완한다.

# run_20261214T115249076908Z_IsaacSim01_parts_rack_geometry_d017e1f4

## 목적과 조건

- 목적 | PR 브랜치 재고 선반 USD 검증
- 가설 | origin/main 기준 PR 브랜치의 장면에 96개 box, 0.14m XYZ, 0.42m shelf depth, flush rows가 있고 forklift가 생성되지 않았다
- 구성 | Isaac Sim 5.1 USD offline validation; PR worktree based on origin/main; no SimulationApp; no forklift spawn
- 관련 이슈 | N/A
- Git | feat-parts-rack-box-layout / c2cb78d0ea9f6ec686380a3a75a212b3594c77a7
- 환경 | IsaacSim01 · Linux-6.14.0-27-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
env PYTHONPATH=/home/rokey/isaacsim/extscache/omni.usd.libs-1.0.1+69cbf6ad.lx64.r.cp311 LD_LIBRARY_PATH=/home/rokey/isaacsim/extscache/omni.usd.libs-1.0.1+69cbf6ad.lx64.r.cp311/bin /home/rokey/isaacsim/python.sh experiments/parts_rack_geometry/configure_parts_rack.py
```

- 시작 / 종료 | 2026-12-14T11:52:49.185494+00:00 / 2026-12-14T11:52:49.386673+00:00
- 명령 종료 결과 | PASS (0)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | 그래프 생성: numpy.core.multiarray failed to import

## 해석과 재현

이 검증은 PR 분리 브랜치 `feat-parts-rack-box-layout`의 기준 `c2cb78d0ea9f6ec686380a3a75a212b3594c77a7`에서 USD stage만 열었다. 96개 box 각각 XYZ 0.14 m, 4단 shelf 깊이 0.42 m, 앞줄 flush 및 각 슬롯의 3단 깊이 배열을 확인했다. `/World/ForkliftRuntime/forklift` prim이 없는 것도 확인했다.

- 성공 기준 | 96개 box 모두 0.14 m XYZ, shelf depth 0.42 m, rows 3, 접근면 flush, forklift prim 없음
- 측정 | wall 0.20 s; simulation time N/A (SimulationApp 미실행)
- 재현 | [명령](commands.sh), [검증기](config/configure_parts_rack.py)
- 제한 | PhysX/그리퍼 파지 NOT TESTED. 기록 도구 그래프 생성은 Matplotlib/NumPy ABI 불일치로 실패.
- 상세 | [선반 수정 보고서](../report.md), [비교표](../comparison_report.md)

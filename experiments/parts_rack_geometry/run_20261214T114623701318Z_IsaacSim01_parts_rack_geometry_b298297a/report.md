# run_20261214T114623701318Z_IsaacSim01_parts_rack_geometry_b298297a

## 목적과 조건

- 목적 | 재고 선반 idempotent 수정 후 USD 최종 검증
- 가설 | 수정 스크립트를 여러 번 적용할 수 있도록 개선한 뒤 저장 USD의 수량/치수/정렬/포크 미생성 검증이 계속 통과한다
- 구성 | Isaac Sim 5.1 USD offline validation; no SimulationApp; read-only; forklift prim must be absent
- 관련 이슈 | N/A
- Git | feat/forklift-prismatic / dd8254e1ead389206d550f3731aa695adfd0bef5
- 환경 | IsaacSim01 · Linux-6.14.0-27-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
env PYTHONPATH=/home/rokey/isaacsim/extscache/omni.usd.libs-1.0.1+69cbf6ad.lx64.r.cp311 LD_LIBRARY_PATH=/home/rokey/isaacsim/extscache/omni.usd.libs-1.0.1+69cbf6ad.lx64.r.cp311/bin /home/rokey/isaacsim/python.sh experiments/parts_rack_geometry/configure_parts_rack.py
```

- 시작 / 종료 | 2026-12-14T11:46:23.745645+00:00 / 2026-12-14T11:46:23.891207+00:00
- 명령 종료 결과 | PASS (0)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | 그래프 생성: numpy.core.multiarray failed to import

## 해석과 재현

저장된 source USD를 오프라인으로 다시 열어 검증했다. 총 96개 박스 각각 XYZ 0.14 m, 4단 선반 각각 깊이 0.42 m, 각 x 슬롯별 깊이 3개 배치, 앞줄과 접근측 선반 끝면 flush 조건이 모두 통과했다. `/World/ForkliftRuntime/forklift` prim은 없다.

- 측정 | box count 96 ea; box dimensions 0.14 m × 0.14 m × 0.14 m; shelf depth 0.42 m; rows per original slot 3 ea; spacing 0.14 m
- 시간 기준 | offline USD stage validation; simulation time N/A; wall time 0.145 s
- 재현 | [명령](commands.sh), [검증 스크립트](config/configure_parts_rack.py)
- 미검증 | PhysX 재생, 실제 그리퍼 접근/파지, box force/contact measurements: NOT TESTED
- 변경 기록 | [검토한 장면 변경](config.diff); 원본 장면 백업은 `/tmp/parts-rack-before-20261214.usd` (15,445,612 bytes, 이 호스트 로컬 전용)
- artifact 오류 | Matplotlib/NumPy ABI 불일치로 그래프 생성 불가. stdout/stderr와 JSON/CSV 메타데이터는 보존됨.

상세 비교 및 한계는 [수정 보고서](../report.md)와 [Run 비교](../comparison_report.md)를 참고한다.

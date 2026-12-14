# PartsRack USD 배치 수정 비교

| Run ID | 목적 | 결과 | 판단 |
|---|---|---|---|
| `run_20261214T114421870495Z_IsaacSim01_parts_rack_geometry_34264304` | source USD 변경 및 저장 후 즉시 재개방 검사 | PASS | 96 boxes, 0.14 m XYZ, shelf depth 0.42 m, 접근면 flush. 지게차 prim 없음. |
| `run_20261214T114454920839Z_IsaacSim01_parts_rack_geometry_00d6e794` | 스크립트 구문 검사 | PASS | Python compile 성공. |
| `run_20261214T114504064326Z_IsaacSim01_parts_rack_geometry_e389e2ab` | 저장된 USD 읽기 전용 검증 | PASS | 96 boxes 및 치수/정렬/collision/forklift 부재 확인. |
| `run_20261214T114623701318Z_IsaacSim01_parts_rack_geometry_b298297a` | idempotent 처리 후 최종 재검증 | PASS | 저장된 장면에서 동일한 치수와 배치 조건 통과. |
| `run_20261214T115249076908Z_IsaacSim01_parts_rack_geometry_d017e1f4` | `origin/main` 기반 PR 브랜치 재검증 | PASS | PR 후보 USD에서 96 boxes, 0.14 m XYZ, 깊이 0.42 m, 접근면 flush, forklift prim absent 확인. |
| `run_20261214T115650023689Z_IsaacSim01_parts_rack_geometry_44fc9b27` | PR HEAD 회귀 테스트 `./test.sh` | PASS | 107 passed, 종료 코드 0, wall time 16.825초. 그래프 생성만 Matplotlib/NumPy ABI 충돌로 실패; 원본 로그에 기록. |

전체 실행은 Isaac Sim USD Python으로 offline stage만 열었다. SimulationApp, 로봇 및 지게차는 시작하지 않았다. 각 Run의 stdout/stderr와 자원 기록은 해당 Run 폴더에 있다. Matplotlib/NumPy ABI 충돌로 그래프 생성 artifact는 unavailable.

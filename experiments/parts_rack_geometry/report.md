# 정비소 부품 재고 선반 배치 수정 보고서

## 목적 및 변경

장면의 작은 부품 재고 선반(`/World/PartsRack`) 박스를 XYZ 각 0.14 m로 통일하고, 선반 깊이를 박스 3개 깊이인 0.42 m로 맞췄다. 기존 박스 32개가 놓였던 각 위치에 깊이 방향 박스 3개를 두어 총 96개를 배치했다. 앞줄은 접근면에 붙여 앞면이 선반 끝선과 일치하고, 두 번째·세 번째 줄은 그 뒤로 이어진다. 선반 판과 양쪽 끝판도 0.42 m 깊이로 줄였다.

## 조건

- 장면: `isaacpjt/repair_shop/assets/environment_setting_robot1_nav_05.usd` (USD crate, 수정 전 15,445,612 bytes)
- 호스트/소프트웨어: IsaacSim01, Linux 6.14, Isaac Sim 5.1.0 USD Python
- 수정 전 기준: `feat/forklift-prismatic`, `dd8254e1ead389206d550f3731aa695adfd0bef5`, dirty worktree
- Isaac SimulationApp은 실행하지 않았다. 로봇이나 지게차를 스폰하지 않았고, 저장된 장면에도 `/World/ForkliftRuntime/forklift`가 없는 것을 검증했다.

## 결과

- 저장 후 USD를 다시 열어 96개 박스가 각 0.14×0.14×0.14 m이고 모두 collision API를 갖는지 확인: PASS.
- 선반 4단 모두 실제 월드 경계 깊이 0.42 m인지 확인: PASS.
- 각 기존 박스 위치의 깊이 3개가 0.14 m 간격으로 배치되고 앞면이 접근측 선반 끝선에 flush한지 확인: PASS.
- 박스가 선반 깊이 경계를 벗어나지 않는지 확인: PASS.
- 지게차 prim 미생성 확인: PASS.
- 오프라인 USD 수정 Run: `run_20261214T114421870495Z_IsaacSim01_parts_rack_geometry_34264304`.
- 저장 후 최종 검증 Run: `run_20261214T114504064326Z_IsaacSim01_parts_rack_geometry_e389e2ab`, `run_20261214T114623701318Z_IsaacSim01_parts_rack_geometry_b298297a`.
- PR 분리 브랜치(`feat-parts-rack-box-layout`, 기준 SHA `c2cb78d0ea9f6ec686380a3a75a212b3594c77a7`)에서 수정 USD를 다시 검증: PASS, Run `run_20261214T115249076908Z_IsaacSim01_parts_rack_geometry_d017e1f4`.
- PR HEAD에서 `./test.sh`: PASS, 107 passed, 종료 코드 0, wall time 16.825초, Run `run_20261214T115650023689Z_IsaacSim01_parts_rack_geometry_44fc9b27`.
- 스크립트 구문 검사 Run: `run_20261214T114454920839Z_IsaacSim01_parts_rack_geometry_00d6e794`.

## 제한 및 미측정

- 그리퍼가 박스에 접근해 실제로 집는 PhysX 동작과 로봇 관절 충돌은 NOT TESTED. 이번 변경은 USD 경계와 배치만 검증했다.
- Simulation time / wall time 기반 물리 측정은 N/A (SimulationApp 실행 안 함).
- 기록 도구 그래프 생성은 시스템 Matplotlib이 NumPy 1.x ABI로 빌드되고 설치 NumPy가 2.5.5여서 실패했다. 실행 판정은 PASS이고 stdout/stderr는 각 Run 폴더에 보존했다.
- 수정 전 15,445,612 byte USD 백업은 `/tmp/parts-rack-before-20261214.usd`에 있다. 이 경로는 해당 호스트의 로컬 임시 저장소이며 공유 저장소가 아니다.

## 재현

저장된 장면 검증은 Isaac Sim 설치 호스트의 저장소 루트에서 실행한다. 스크립트 기본 동작은 읽기 전용이다.

```bash
env PYTHONPATH=/home/rokey/isaacsim/extscache/omni.usd.libs-1.0.1+69cbf6ad.lx64.r.cp311 \
  LD_LIBRARY_PATH=/home/rokey/isaacsim/extscache/omni.usd.libs-1.0.1+69cbf6ad.lx64.r.cp311/bin \
  /home/rokey/isaacsim/python.sh experiments/parts_rack_geometry/configure_parts_rack.py
./test.sh
```

검증 스크립트는 `--apply`를 주지 않으면 읽기 전용이다. Run 로그와 환경 정보는 위 Run ID의 `logs/`, `metadata.json`, `resources.csv`에 있다.

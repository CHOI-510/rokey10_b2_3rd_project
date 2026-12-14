# run_20261214T061627559702Z_IsaacSim01_tool_layout_5c33e03d

## 목적과 조건

- 목적 | 여섯 도구를 공구정리대 긴 방향 9.9m 구간에 재배치
- 가설 | 도구 순서와 1.7m/2.4m 간격이 상판 폭 80% 이상을 사용하고 좌표 검증이 통과한다
- 구성 | ROS_DOMAIN_ID=137; Isaac USD SDK offline stage inspection; no SimulationApp/PhysX playback
- 관련 이슈 | N/A (공구 배치 조정)
- Git | feat/tool-layout / 606fb01c5f913411dd80f055394e9c1935ca6453
- 환경 | IsaacSim01 · Linux-6.14.0-27-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
bash experiments/tool_layout/validate.sh
```

- 시작 / 종료 | 2026-12-14T06:16:27.587988+00:00 / 2026-12-14T06:16:43.962805+00:00
- 명령 종료 결과 | PASS (0)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | 없음

## 해석과 재현

- 도구 여섯 개가 상판의 X 길이 9.9m, 상판 폭의 83% 구간을 차지하고 좌→우 품목 순서를 유지한다.
- 중심 간격 1.7m(같은 종류), 2.4m(종류 묶음 사이). 각 도구 상판 안착, 방향, 충돌체, robot별 pick 좌표 검사 PASS.
- 회귀 테스트 107 passed (15.94s); `git diff --check` 통과.
- 실제 렌더링과 robot base 접근/팔 grasp: NOT TESTED. 오른쪽 도구들은 기존 tool_rack 좌표에서 닿는다고 간주하지 않았다.
- 좌표는 [배치표](../../../docs/TOOL_TABLE.md)에 반영했다.

![실측 그래프](figures/measurements.png)

# run_20261214T060104329916Z_IsaacSim01_tool_layout_273527b8

## 목적과 조건

- 목적 | 공구 여섯 개를 로봇 접근 쪽 테이블 긴 면에 지정 순서로 재배치
- 가설 | 소켓렌치·오픈렌치·드릴 각 2개가 상판에 놓이고 grasp 좌표와 충돌체가 확인된다
- 구성 | ROS_DOMAIN_ID=137; Isaac USD SDK offline stage inspection; no SimulationApp/PhysX/GUI playback
- 관련 이슈 | N/A (환경 통합)
- Git | feat/tool-layout / 7e88e40f4f06c1325166f788cdbd33da4051dbfa
- 환경 | IsaacSim01 · Linux-6.14.0-27-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
bash experiments/tool_layout/validate.sh
```

- 시작 / 종료 | 2026-12-14T06:01:04.363822+00:00 / 2026-12-14T06:01:21.324012+00:00
- 명령 종료 결과 | PASS (0)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | 없음

## 해석과 재현

- 실제 ToolTable 상판 경계를 기준으로 여섯 도구의 배치·충돌체를 검사했고, robot1/robot2별 `driver`, `wrench`, `socket_wrench`의 PickTarget 월드 좌표를 계산했다.
- 왼쪽에서 오른쪽으로 소켓렌치 2개, 간격, 오픈렌치 2개, 간격, 드릴 2개 순서가 확인됐다. 좌표는 [배치표](../../../docs/TOOL_TABLE.md)에 기록했다.
- 회귀 테스트 107 passed (16.54s). `git diff --check` 통과.
- GUI/PhysX 재생, 로봇 팔 접근과 파지 성공률: NOT TESTED. 실행 중 Isaac Sim의 RTX LiDAR 그래프에서 빈 scan 오류가 반복되어 실제 렌더 시험을 중단했다. LiDAR 코드는 수정하지 않았다.

![실측 그래프](figures/measurements.png)

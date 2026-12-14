# run_20261214T051123143504Z_IsaacSim01_tool_layout_12054f52

## 목적과 조건

- 목적 | ToolTable 도구 4개 배치와 로봇별 Prim 좌표 지정
- 가설 | 네 도구가 상판에 놓이고 충돌체와 로봇별 pick target이 설정되며 회귀 테스트가 통과한다
- 구성 | ROS_DOMAIN_ID=137; Isaac USD SDK offline stage inspection; no SimulationApp/PhysX/GUI playback
- 관련 이슈 | N/A (환경 통합)
- Git | feat/tool-layout / dd8254e1ead389206d550f3731aa695adfd0bef5
- 환경 | IsaacSim01 · Linux-6.14.0-27-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
bash experiments/tool_layout/validate.sh
```

- 시작 / 종료 | 2026-12-14T05:11:23.224218+00:00 / 2026-12-14T05:11:39.826852+00:00
- 명령 종료 결과 | PASS (0)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | 없음

## 해석과 재현

- 실제 통합 장면에서 상판 범위와 높이를 읽고 도구 네 개의 월드 좌표를 검사했다. 네 도구 모두 상판에 안착하고 충돌체가 존재한다.
- robot1/robot2 각각 `driver`와 `wrench`가 서로 다른 도구 Prim과 pick target을 선택하도록 설정했다. 카메라 인식은 사용하지 않는다.
- 회귀 테스트 107 passed (16.17s). `git diff --check` 통과.
- Isaac PhysX 재생, GUI 관제 연결, 실제 arm reach / grasp 및 도구 운반: NOT TESTED. 실행 중인 Isaac Sim을 중복 실행하지 않았다.
- 픽 목표 좌표는 [공구정리대 배치 문서](../../../docs/TOOL_TABLE.md)에 기록했다. 실제 물리 접근 오차 및 파지 성공률은 N/A.

![실측 그래프](figures/measurements.png)

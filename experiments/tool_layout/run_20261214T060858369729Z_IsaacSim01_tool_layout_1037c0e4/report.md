# run_20261214T060858369729Z_IsaacSim01_tool_layout_1037c0e4

## 목적과 조건

- 목적 | 드릴·소켓렌치 손잡이를 로봇 쪽으로 회전하고 도구 간격 확대
- 가설 | 방향·목표좌표와 넓어진 배치가 상판 범위 및 로봇 접근 위치 기준으로 유효하다
- 구성 | ROS_DOMAIN_ID=137; Isaac USD SDK offline stage inspection; active Isaac session not restarted
- 관련 이슈 | N/A (공구 배치 조정)
- Git | feat/tool-layout / 911c1ec6ab6d9005cb9d4cd516955a1ec837d330
- 환경 | IsaacSim01 · Linux-6.14.0-27-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
bash experiments/tool_layout/validate.sh
```

- 시작 / 종료 | 2026-12-14T06:08:58.396053+00:00 / 2026-12-14T06:09:14.980636+00:00
- 명령 종료 결과 | PASS (0)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | 없음

## 해석과 재현

- 드릴과 소켓렌치를 180° 회전해 손잡이가 로봇 쪽을 향하도록 배치했다. 드릴 PickTarget은 실제 손잡이 중심으로 이동했다.
- 인접 도구 중심 간격은 같은 종류 0.35m, 종류 사이 0.45m로 확대했다. 모델 경계 사이 최소 간격도 오프라인 검사에서 0.20m를 넘는다.
- 여섯 도구의 상판 안착, 순서, 방향, robot별 좌표와 충돌체 검사 PASS.
- 회귀 테스트 107 passed (16.22s); `git diff --check` 통과.
- 실제 화면 렌더링과 팔 reach/grasp는 NOT TESTED. 기존 Isaac 세션은 변경 사항을 다시 열지 않았고, 물리 파지 성공 여부는 N/A.
- 새 pick 좌표는 [공구정리대 배치표](../../../docs/TOOL_TABLE.md)에 기록했다.

![실측 그래프](figures/measurements.png)

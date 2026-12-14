# 공구정리대 도구 배치

Isaac 실행 시 `/World/ToolTable` 상판 위에 전동 드릴 2개와 스패너 2개를
배치한다. 원본 `environment_setting_robot1_nav_05.usd`는 수정하지 않는다.
기존 회색 placeholder 3개만 session layer에서 숨기고, 네 도구는 실제 USD
Prim 및 충돌체로 생성한다.

로봇은 인식 카메라 결과를 기다리지 않고 `sim_config.yaml`의 `prim`과
`pick_prim_by_robot`로 도구 위치를 읽는다. ROS 품목 ID `driver`는 드릴,
`wrench`는 스패너에 대응한다.

| 로봇 | 명령 품목 | 도구 | 집기 목표 월드 좌표 (m, X/Y/Z) |
|---|---|---|---|
| robot1 | `driver` | 드릴 1 | `(-2.340, -8.990, 0.985)` |
| robot1 | `wrench` | 스패너 1 | `(-2.370, -9.440, 0.809)` |
| robot2 | `driver` | 드릴 2 | `(-1.740, -8.990, 0.985)` |
| robot2 | `wrench` | 스패너 2 | `(-1.770, -9.440, 0.809)` |

검증은 `experiments/tool_layout/check_tool_layout.py`로 실행한다. USD 구조,
상판 안착, 충돌체, robot별 품목 매핑을 오프라인으로 확인한다. 실제 GUI,
관제 ROS 시나리오 및 PhysX grasp는 아직 실행하지 않았다.

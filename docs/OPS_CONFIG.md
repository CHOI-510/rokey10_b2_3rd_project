# 최종 운영 시나리오 설정 · 값 → 파일

관제 좌표·품목은 `repair_common/config`, Isaac 기하(프림·파지·놓기 오프셋)는 `isaacpjt/repair_shop/sim_config.yaml` 이 출처다.
두 파일의 품목·장소 ID 가 어긋나면 `repair_common/test/test_ops_config.py` 가 실패한다.

| 값 | 파일 |
|---|---|
| 로봇 · 장착 · 기본 가동(`active`) · 배터리 | `repair_common/config/robots.yaml` |
| 장소 좌표 · 대기 칸(`wait`) · `status: provisional` · 작업장 · 구역(zones) | `repair_common/config/locations.yaml` |
| 품목 `requires` · `supply_skill` · `cleanup_requires` · `cleanup_to` · `pick_from` | `repair_common/config/locations.yaml` (items) |
| 재고 초기값 · 최소 수량 · 시연 재고(`demo`) | `repair_common/config/inventory.yaml` |
| 실행부 준비 여부(UNSUPPORTED 거절) | `repair_common/config/capabilities.yaml` |
| 작업 유형(로봇 수 · 단계별 hw · rmf_bid · 필요 기능) · 명령 | `repair_common/config/task_types.yaml` |
| RMF waypoint · lane (모든 정차 장소) | `repair_common/config/rmf_topology.yaml` |
| RMF 허용 목적지 | `rmf.launch.py` 가 topology 에서 생성 (`rmf_allowed_waypoints`) |
| RMF 협동 stage · route_zones | `repair_common/config/rmf_policy.yaml` |
| 자동 대피 refuge · 작업별 경로 구역 | `locations.yaml` (`refuge_*` · zones `bumper_route_*` `waste_route`) · `rmf_policy.yaml` `cooperative.tasks` |
| 시험용 품목 UI 제외 | `locations.yaml` items `legacy: true` |
| Isaac 프림 · 파지 · 놓기 위치 | `isaacpjt/repair_shop/sim_config.yaml` (관제 수정 금지) |

## 시연 재고 반영

관제는 시작할 때 기존 DB 재고를 덮어쓰지 않는다. 시연 수량(`inventory.yaml` 의 `demo`)은 명시적으로 한 번만 반영한다.

```bash
ros2 run repair_control cli inventory apply-demo          # 실행 중인 관제에 반영 + 이벤트(category=inventory)
ros2 launch repair_bringup pc_b.launch.py apply_demo_inventory:=true   # 이번 기동에서 1회 (기본 false)
```

## provisional 좌표

신규·변경 장소는 `status: provisional` 이다. 주행단이 실측 좌표를 확정하면 yaml 의 x·y·yaw 를 바꾸고 `status` 줄만 지운다
(rmf_topology 의 링크는 그대로). `real_mode:=true` (rmf.launch.py 의 live profile 이 자동 지정) 에서는 provisional 장소 이동을 거절하고
상태판(`LocationState.provisional`)에 표시한다.

## 기본 가동 로봇

`robots.yaml` 의 `active: [robot1, robot2, robot3]` 가 `robots:=` 를 비웠을 때의 기본이다 (robot4 설정은 보존).
`rmf.launch.py` 의 `robots` 기본값(robot1,robot2)은 인자 계약 유지를 위해 그대로이므로 3대는 `robots:=robot1,robot2,robot3` 로 지정한다.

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
| RMF waypoint · lane (모든 정차 장소) | `extensions/repair_openrmf/config/rmf_topology.yaml` |
| RMF 허용 목적지 | `rmf.launch.py` 가 topology 에서 생성 (`rmf_allowed_waypoints`) |
| RMF 협동 stage · route_zones | `repair_common/config/cooperative_policy.yaml` |
| 자동 대피 refuge · 작업별 경로 구역 | `locations.yaml` (`refuge_*` · zones `bumper_route_west/road/rack` `waste_route`) · `cooperative_policy.yaml` `cooperative.tasks` |
| 차량 동선 구역 | `locations.yaml` zones `vehicle_entrance` · `vehicle_route_liftN`(큰 길) · `vehicle_arc_liftN`(회전) · `lane_liftN` ↔ `equipment.yaml` `routes` |
| 멀티 PC 배치 · PC IP | `repair_common/config/deploy.yaml` (`up.launch.py`) |
| 시험용 품목 UI 제외 | `locations.yaml` items `legacy: true` |
| Isaac 프림 · 파지 · 놓기 위치 | `isaacpjt/repair_shop/sim_config.yaml` (관제 수정 금지) |

## 장소 (#85 새 지도 · 12/16)

로봇이 서는 자리만 둔다 (27곳 · 물건 위치는 `sim_config.yaml`). 그림은 [README 지도](../README.md#map) · `python3 extensions/repair_openrmf/tools/render_shop_map.py`.

| 구역 | 장소 | 품목 · 용도 |
|---|---|---|
| 판매대 | `retail_shelf` · `retail_shelf_wait` · `retail_shelf_search_start` | 전구박스 · 엔진오일통 · 워셔액통 (선반 탐색) |
| 부품창고 | `stock` · `stock_wait` | 재고박스 소 · 대 (흡착) |
| 범퍼 보관대 | `coop_stage_leader` · `coop_stage_follower` | 앞 범퍼 2대 협동 집결 · `front_bumper` 재고 위치 |
| 공구정리대 1 · 2 | `tool_rack` · `tool_rack_2` | 공구상자 A · B (각 정리대 A2 · B2) — 지금 재고 위치는 `tool_rack` 하나 (정리대별 재고 · 2 로 보내기는 후속) |
| 정비구역 N | `lift_N_tray` · `lift_N_wait` · `lift_N_bonnet` · `lift_N_pour` | 작업대 앞 · 대기 · ASSIST |
| 공용 범퍼 거치대 | `bumper_rack_park_1/2` | 정비구역 1 · 2 공용 · `lift_1` park(정비 중 대기 칸) 겸용 · 정비구역 2 는 park 없음 → 운반 후 복귀 |
| 쓰레기통 · 충전 · 대피 | `waste` · `waste_wait` · `charge_A ~ D` · `refuge_west` · `refuge_east` | 정리 · 충전 · 자동 대피 |

RMF 도로망은 가운데 큰 길 우측통행 2차선(`eb_*` → 동쪽 · `wb_*` ← 서쪽 · 같은 x 사다리) + 목적지 양방향 진입로다. 좌표를 바꾸면 `python3 -m pytest extensions/repair_openrmf/test` 의 `rmf_graph` 시험이 lane 여유(외접원 0.688 m) · 충전소 왕복을 다시 검사한다.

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
**주의 (12/16)**: 줄인 정비소 좌표는 전부 장면에서 계산한 값이고 Isaac 주행으로는 아직 확인하지 않았다. 새 지도 배치에서 `retail_shelf` · `coop_stage_*` · `lift_N_tray` · `charge_*` 외 대부분이 provisional 이다. `up.launch.py` 는 `real_mode:=false` 가 기본이라 RMF 모드에서도 이 장소들로 간다 (좌표는 모두 `rmf_graph` 충돌 지도 검사를 통과한 값). `rmf.launch.py` 를 직접 쓰면 live 기본이 `real_mode=true` 이므로 `real_mode:=false` 를 붙인다. 실측으로 확정한 장소는 `status` 줄을 지우고, 전부 확정되면 `real_mode:=true` 로 다시 막는다.

## 기본 가동 로봇

`robots.yaml` 의 `active: [robot1, robot2, robot3]` 가 `robots:=` 를 비웠을 때의 기본이다 (robot4 설정은 보존).
`rmf.launch.py` 의 `robots` 기본값(robot1,robot2)은 인자 계약 유지를 위해 그대로이므로 3대는 `robots:=robot1,robot2,robot3` 로 지정한다.

## 에셋 · 배치를 바꿀 때 (전원 공통)

| 바꾸는 것 | 고치는 곳 (한 군데) |
|---|---|
| 물품 · 장비 파일, 크기, 질량 | `facility/repair_equipment/asset/` 의 파일 + `repair_common/config/assets.yaml` |
| 로봇이 서는 자리 | `repair_common/config/locations.yaml` (충전소는 `sim_config.yaml` 의 `spawn` 도) |
| 범퍼 거치대 · 운반 모서리 | `isaacpjt/repair_shop/sim_config.yaml` 의 `bumper_transport` |
| 장면 USD | 지도를 다시 만든다: `python3 tools/layout/scene_map.py --write robotics/repair_navigation/maps` |

- 에셋 파일은 `facility/repair_equipment/asset/` 에 한 벌만 둔다. 다른 폴더에 복사하지 않는다.
- 코드에는 경로와 좌표를 적지 않는다. Isaac 코드는 `shop_config.asset_path('toolbox_A')` · `shop_config.location('charge_A')` 를 쓴다.
- **PR 을 올리기 전에** 최신 main 을 합치고 아래 두 개를 실행한다. PR 마다 자동으로도 돈다.

```bash
pip install usd-core numpy scipy pillow pyyaml opencv-python-headless
./test.sh
python3 tools/layout/check_shop.py      # 에셋 · 장면 · 좌표 · 지도 · 범퍼 운반 경로 비교 (약 1분, Isaac 필요 없음)
```

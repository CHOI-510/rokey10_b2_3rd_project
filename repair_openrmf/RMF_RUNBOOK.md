# Open-RMF 이동 (`move_backend:=rmf`) 실행

> 기준: main `17dd8f8` (#105 병합). [아키텍처 · RMF 시퀀스](../docs/ARCHITECTURE.md#이동) · [인터페이스 · RMF 토픽](../docs/INTERFACES.md#open-rmf-연동-move_backendrmf)

| 단계 | 구현 | 검증 (자세한 근거는 [로드맵 「지금까지」](../docs/ROADMAP.md#지금까지)) |
|---|---|---|
| L1 · L2 이동 조율 | #55 | 단위 · Fake 2대 1회. Isaac 실주행 미검증 |
| L3-A 구역 → lane closure | #60 · #70 | 단위 · Fake 2대 시나리오별 1회. Isaac 미검증 |
| L3-B Dispatcher 입찰 | #62 · #72 | 단위 · Fake 2대 PASS(혼합 장비 조건 포함). 4대 · Isaac 미검증 |
| L3-C 협동 ↔ RMF | #61 | 단위 시험만. Fake · Isaac 미검증 |

관제 · 작업 흐름 · 목적지 예약은 그대로이고 **주행 요청만** RMF(Easy Full Control)를 거칩니다.
`robot1` · `robot2` → RMF Schedule 이 교통 조율 → adapter → 기존 `/robotN/move_to` → Nav2.
기본 시연은 `reservations` + Nav2이며 기본 빌드에서 이 패키지는 제외됩니다. 이 문서는 선택 RMF 연구·데이터 수집 경로입니다. 실제 RMF/Isaac 통합 및 ON/OFF 정량 비교는 미검증입니다. [기존 검증 근거](../docs/TESTING.md#pr-105-검증-기록)

## 준비 (PC B)

```bash
sudo apt install ros-jazzy-rmf-fleet-adapter ros-jazzy-rmf-fleet-adapter-python \
  ros-jazzy-rmf-traffic-ros2 ros-jazzy-rmf-task-msgs ros-jazzy-rmf-task-ros2 python3-uvicorn python3-wsproto
cd <ws>/src && git clone -b feat-move-mode https://github.com/CHOI-510/repair_rmf.git
git -C repair_rmf checkout c388eb398faa7c73dae57dc5ccd96a979b3b572d   # rmf_policy.yaml 의 pin (feat-move-mode = feat-26-l3b-dispatch(82793bb) + MoveTo.mode)
cd <ws>/src/repair_project
source setup_env.sh b rmf   # 로컬 DDS 설정은 b local rmf
```

## 실행

```bash
# PC A: Isaac(--robots robot1,robot2) 뒤에
ros2 launch repair_bringup pc_a.launch.py robots:=robot1,robot2

# PC B: RMF + 관제 (pc_b.launch.py 대신)
ros2 launch repair_openrmf rmf.launch.py                      # 실주행: TF 위치 · live graph
```

| 인자 | 기본 | 설명 |
|---|---|---|
| `profile` | `live` | `fake`: amcl 위치 · 전체 graph (PC A 는 `use_fake:=true use_sim_time:=false`, 비전은 `pc_c.launch.py use_fake:=true`) |
| `discovery_range` | 빈 값 | `ROS_AUTOMATIC_DISCOVERY_RANGE`. 한 대에서 격리 시험할 때 `LOCALHOST` |
| `db_path` | `~/.ros/repair.db` | 관제와 adapter 가 같은 파일을 씁니다 |
| `gui` · `web` · `control` | true · false · true | `control:=false` 면 RMF 만 |
| `robots` | `robot1,robot2` | RMF fleet 로봇. PC A 의 `robots:=` 와 같게. 충전소가 서로 달라야 함 (`robot1,robot2,robot3,robot4` 가능) |
| `move_mode` | `true` | 고정 adapter pin이 MoveTo.mode를 채운다 (경유 TRANSIT · 최종 FINAL). `false`는 호환성 진단용이며 빈 mode는 주행단에서 FINAL로 처리 |
| `zone_lanes` | `false` | L3-A. 차량이 동선 구역을 잠그면 그 구역의 RMF lane 을 닫는다 (아래) |
| `rmf_timeout_sec` | `600` | 관제가 RMF 도착을 기다리는 한도(초 · wall clock). 3대 이상은 교통 대기·우회로 300 s 가 부족해 600 으로 올림. 걸리면 이동이 취소됨. (`rmf_backend` 기본 300 은 그대로 → `pc_b.launch.py` 단독 경로 무영향) |
| `allocator` | `own` | `rmf_bid` 면 L3-B. `rmf_task_dispatcher` 를 함께 띄운다 (아래) |
| `cooperative` | `false` | L3-C. rmf 모드에서 협동 운반을 받는다 (아래) |
| `graph_dir` | `~/.ros/rmf_graph` | 만든 nav graph · zone lane 파일 위치 |

`reservations` 로 돌아가려면 위 launch 를 끄고 `pc_b.launch.py robots:=robot1,robot2` 를 실행합니다.
전환 전에는 로봇이 정지해 있어야 합니다.

### RMF waypoint → MoveTo 계약

- `rmf_policy.yaml`의 adapter revision `c388eb398faa7c73dae57dc5ccd96a979b3b572d`가 `move_mode_enabled`와 `MoveTo.mode`를 지원해야 한다. 이 launch는 기본으로 켠다.
- 각 RMF itinerary waypoint는 adapter의 MoveTo goal 하나로 전달된다. adapter는 예약 목적지를 원장과 대조해 중간 지점 `TRANSIT`, 최종 지점 `FINAL`을 채운다. `MoveTo`의 빈 mode는 `FINAL`이다.
- `TRANSIT`은 주행단의 최종 정렬/미세 보정 단계를 건너뛰지만 Nav2 `NavigateToPose` 액션의 각 waypoint를 하나로 합치지 않는다. Nav2가 waypoint마다 도착·정지할 수 있으므로 완전한 연속 주행이나 회전 제거는 보장하지 않는다. itinerary 전체를 Nav2 경로로 실행하려면 adapter와 MoveTo 간 경로 단위 인터페이스가 추가로 필요하며 현재 pin에는 포함되지 않는다.
- RMF graph vertex 좌표, `locations.yaml` 목적지, Nav2 map goal은 모두 같은 `map` frame의 x/y/yaw를 사용한다. graph의 lane 생성은 `shop_collision.yaml` 점유 격자에 대한 clearance 검사다. 별도 좌표 변환은 없다.
- 현재 속도 설정은 RMF fleet linear 0.8 m/s, Nav2 MPPI `vx_max` 1.4 m/s다. 이는 허용 상한 비교일 뿐 실주행 속도 측정값이 아니며 이번 CPU/Fake 검증에서 실제 속도·RTF는 N/A다. 측정 전 제한값은 변경하지 않는다.
- 전방 카메라는 `base_link` 전방 장착을 전제로 한다. RMF waypoint yaw를 MoveTo/Nav2 목표 yaw로 전달하지만 실제 카메라 광축과 주행 방향 일치는 Isaac 검증 전까지 NOT TESTED다.

## 시연 · 비교

```bash
ros2 run repair_control cli summon robot1 stock_wait
ros2 run repair_control cli summon robot2 waste_wait      # 바로 이어서 → 동시 이동
ros2 run repair_control cli cancel T001                   # 작업 취소 (소환은 estop on 으로 정지)
sqlite3 ~/.ros/repair.db "SELECT step, ok, ROUND(ended_at-started_at,1) AS sec FROM task_steps ORDER BY id"
```

소환은 `task_id='SUMMON'`, step `<백엔드> 소환 <장소>` 로 남습니다.

## 알아둘 동작

- 도로망(12/16 · #92): 가운데 큰 길 우측통행 2차선 + 사다리 + 목적지 양방향 진입로. 모든 lane 이 `shop_collision` 에서 외접원 0.688 m 여유를 통과해 `fixed_heading` 제외 장소가 없다 (예전 `stock` · `waste` 거절 해제).
- `rmf.launch.py` live 기본은 `real_mode=true` 라 `status: provisional`(추정) 장소로 가는 이동을 거절합니다. 새 지도는 대부분 추정 좌표이므로 확정 전에는 `real_mode:=false` 를 붙입니다 (`up.launch.py` 는 기본 false). [OPS_CONFIG](../docs/OPS_CONFIG.md#provisional-좌표)
- 협동 운반(`front_bumper`)은 거절합니다. `cooperative:=true`(L3-C)일 때만 받습니다.
- 품목의 장착 조건(그리퍼 · 흡착)은 rmf 모드에서도 관제 Allocator 가 먼저 거릅니다. 흡착 로봇(robot3 · 4)을 RMF fleet 에 넣으려면 `robots:=` 에 함께 적습니다.
- RMF 이동 중이거나 정지 미확인이면 장비의 동선 구역 잠금을 거절하고, 구역이 잠겨 있으면 새 이동을 보류합니다.
- 비상정지로 끊긴 소환은 다시 보내지 않습니다. 해제 후 다시 소환합니다.
- 응답 유실 · 정지 미확인이면 예약을 유지하고 그 로봇과 다른 로봇의 새 이동을 막습니다. 로봇이 멈춘 것을 확인하고 RMF · 관제를 다시 시작합니다.
- 정지 확인은 RMF terminal 상태, MoveTo action 비활성, 새 TF와 odometry 표본의 정지 속도·위치 일관성을 모두 요구한다. cancel 서비스 응답은 추적용이지 정지 증거가 아니다. TF age는 `/clock`과 TF header의 sim time으로, 수신 정체는 monotonic wall time으로 각각 판정하며 로그에도 두 값을 분리해 남긴다. 미확정이면 transit·목적지 예약과 장비 인터락을 유지한다.
- 인접 정차 지점 간격이 1.2 ~ 1.6 m 인 곳(판매대 · 정비구역 2 보닛/붓기/대기)은 RMF vicinity 두 배보다 좁아, 두 대가 함께 서면 RMF 가 대기시킬 수 있습니다(미검증).

## L3-A · 장비 구역 잠금 → RMF lane closure (`zone_lanes:=true`)

```bash
ros2 launch repair_openrmf rmf.launch.py zone_lanes:=true
```

- graph 를 만들 때 `locations.yaml` 의 `zones`(rect · places)에 걸리는 lane 을 `<graph_dir>/{live,fake}.zone_lanes.yaml` 로 만든다. 걸리는 lane 이 없는 구역은 빠진다. `manifest.json` 의 `zone_lanes` 에 lane 이름이 남는다.
- 관제는 구역 잠금 · 해제 때마다 `/repair_rmf/zone_locks` 로 전체 스냅샷을 보내고, adapter 가 lane 을 닫은 뒤 `/repair_rmf/lane_ack` 로 응답한다.
- 장비 명령은 **ack 를 받은 뒤에만** 보낸다 (최대 5 초, 넘으면 잠금을 풀고 명령 거절).
- ack 가 확인된 동안 다른 로봇의 RMF 이동은 막지 않는다 (RMF 가 닫힌 lane 을 피해 계획). 끄면(#55) 구역 하나만 잠겨도 모든 RMF 이동을 보류했다.
- 구역 안에 있거나 구역 장소로 가는 로봇, 구역 rect 를 1.5 m 넓힌 범위 안에서 RMF 이동 중인 로봇, 정지 미확인 이동이 있으면 잠금을 거절한다.
- lane closure 는 RMF 경로 계획 제약이다. 물리 충돌 방지는 Nav2 · Collision Monitor 가 맡는다.
- `vehicle_entrance` 는 rect 가 없어 lane 에 매핑되지 않는다 (차량 상호 배제용). 차량 경로의 lane 은 `vehicle_route_lift1` · `vehicle_route_lift2` 로 닫는다.

## L3-B · RMF Dispatcher 입찰 배정 (`allocator:=rmf_bid`)

```bash
ros2 launch repair_openrmf rmf.launch.py allocator:=rmf_bid        # rmf_task_dispatcher 함께 기동 · adapter accept_dispatched_tasks
```

- 대상: 로봇을 지정하지 않은 **품목 1개 · 협동 아닌** 요청. 나머지는 지금처럼 관제 Allocator(own).
- 흐름: 작업 생성(로봇 미정 · ALLOCATING) → 원장 `robot_id='*'` 행 → `dispatch_task_request`(compose go_to_place, 첫 구간 pick_from) → Dispatcher 입찰(`rmf_policy.yaml dispatcher.bidding_time_window`, 2 s) → relay 의 `assigned_to` + `underway` → 관제 기준 대기 로봇이면 원장 배정 · 그 이동을 넘겨받아(adopt) 도착 확인 → 기존 FSM.
- 입찰은 한 번에 하나. 앞 입찰이 배정 확정되거나 폴백될 때까지 다음 입찰은 기다린다.
- 바쁜 로봇 제외: 관제가 `/repair_rmf/dispatch_eligible`(latched `{seq, eligible}`)로 대기 중 · 배터리 기준 이상이며 **그 품목의 `requires`(그리퍼 · 흡착, `locations.yaml`)를 만족하는** 로봇만 입찰 직전에 알리고, adapter 가 그 로봇만 `commission.accept_dispatched_tasks=True`.
- 조건에 맞는 유휴 로봇이 0대면 입찰하지 않고 own 으로 처리한다(own 도 못 정하면 거절).
- `rmf_bid_timeout_sec`(기본 10 s) 안에 배정이 확정되지 않거나, 관제 기준으로 바쁜 로봇이 뽑히면 booking 취소 → 정지 확인 → own 으로 배정. 정지를 확인하지 못하면 RMF 이동을 보류한다.
- 관제 재시작 때 남은 `'*'` 행은 격리(모든 RMF 이동 보류)된다. 로봇 · RMF 를 확인하고 다시 시작한다.

## L3-C · 협동 운반 ↔ RMF (`cooperative:=true`)

```bash
ros2 launch repair_openrmf rmf.launch.py zone_lanes:=true cooperative:=true      # PC A: pc_a.launch.py cooperative_transport:=true
```

- 꺼져 있으면(기본) rmf 모드의 `front_bumper` 요청은 지금처럼 거절한다.
- 켜면: 접수 → RMF 로 두 대를 `coop_stage_leader` · `coop_stage_follower` 에 동시에 보냄 → 둘 다 도착 · 정지 확인 → 협동 구역 잠금(`acquire_transport`, L3-A 로 lane 닫힘 · ack 최대 5 s) → 협동 실행기 Action(그대로) → 실행기 정지 확인 → 위치 재동기화(정지 pose 와 가장 가까운 장소) → 구역 해제 · lane 열림.
- 집결 지점은 실행기의 `BUMPER_STAGE_*` 와 같은 좌표라서 실행기의 집결 단계는 같은 자리 MoveTo 로 바로 끝난다. 두 값이 달라지면 실행기가 다시 Nav2 로 움직인다.
- 집결 지점 · 운반 경로 구역은 `cooperative_policy.yaml` `cooperative` 에서 읽는다. 경로 구역은 `locations.yaml` zones 에 rect 를 넣고 이름만 `route_zones` 에 추가한다.
- 후속 통합: 집결 및 운반 경로 좌표 검증, 구역 rect 확정 및 `route_zones` 설정.
- 협동 중 두 로봇의 Nav2 이동은 RMF schedule 에 보이지 않는다. 다른 로봇과의 분리는 구역 잠금(lane closure)과 Nav2 · Collision Monitor 가 맡는다.
- 협동 후 위치를 장소와 맞추지 못하면 그 로봇을 위치 모름으로 두고 새 RMF 이동을 보류한다. 로봇을 확인하고 관제 · RMF 를 다시 시작한다.

## 협동 작업 중 관제가 꺼졌을 때

범퍼 작업이 끝나지 않은 기록이 있으면 관제는 `협동 작업 정지 상태 복구 필요` 를 내고 시작하지 않는다. DB 를 지우지 말고 관제를 끈 상태에서:

```bash
ros2 run repair_control coop_recover                                        # 남은 작업과 확인 목록 (변경 없음)
ros2 run repair_control coop_recover --confirm --by 이름                     # 현장 확인 후 닫기 · 이력 보존
ros2 run repair_control coop_recover --confirm --by 이름 --bumper-at-rack    # 범퍼가 보관대에 그대로면 재고 +1
```

`db_path` 를 바꿔 실행했다면 `--db <경로>` 를 붙인다. 관제는 로봇이 충전소에 있다고 보고 시작하므로, 먼저 두 로봇을 충전소로 옮기거나 Isaac 을 다시 시작한다.

## C단계 · 작업별 협동 · ASSIST · 자동 대피

- `cooperative_policy.yaml` `cooperative.tasks` 에 작업(`BUMPER_SUPPLY` `BUMPER_DISPOSE` `ASSIST`)별 `stages`(leader/follower 집결 waypoint)와 `route_zones`(작업장별 구역)를 둔다. `allow` 에 있는 작업만 RMF 모드에서 접수한다. `gather(pair, check, task_type)` 이 작업별 stage 로 두 대를 동시에 보낸다. `tasks` 가 없으면 기존 협동 설정 그대로다.
- 범퍼 공급 경로 구역 = `bumper_route_west` · `road` · `rack` (보관대 → 서쪽 통로 → 큰 길 → 공용 거치대). 범퍼 폐기 = 공용 거치대(`bumper_rack_park_1/2` 집결) → `waste`(행선 미정), 흐름은 공급과 같다 (`CooperativeRunner` 재사용). 재고는 건드리지 않는다.
- ASSIST: gripper + suction 동시 확보(부분 배정 없음 · 부족하면 대기열) → gripper 판매대 `shelf_search_pick` → `<작업장>_pour`, suction → `<작업장>_bonnet` → 도착 · 정지 → `lane_<작업장>` 잠금 → `bonnet_open` → `pour` → gripper 퇴각 확인 → `bonnet_close` → 해제. 보닛을 연 채 실패하면 흡착을 풀지 않고 해당 로봇을 QUARANTINED, 구역 잠금 유지 → 실행부 안전 확인 후 `SUMMON` 으로 해제.
- 자동 대피(`capabilities.features.evacuation`): 차량 입출고 · 범퍼 협동 · ASSIST 구역을 잠그기 전에 구역 안(대기 칸 포함) 로봇을 ``refuge_west` · `refuge_east`` 로 보내고(YIELDING · 단계 경계에서 일시정지) 정지 확인 뒤 잠근다. 해제 · 정지 확인 후 원래 자리로 돌려 같은 단계를 재개한다. 파지 중 · 협동 중 · 보닛 유지 중 · 격리 로봇은 옮기지 않는다 — 장비 명령은 `대피 불가 (robotN …)` 로 보류된다.
- 실제 RMF 확인 필요: adapter 충전 / idle 동작, ASSIST 집결 = `lift_1_wait` · `lift_2_wait`(전용 자리 없음).

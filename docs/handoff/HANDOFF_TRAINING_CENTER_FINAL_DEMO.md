# 교육장 PC 이어받기 최종 시연 통합·60 Hz E2E 검증 인수인계서

> **대상:** 교육장 PC에서 본 작업을 이어받는 AI 에이전트 및 통합 담당자  
> **작성일:** 2026-12-18 (KST) · **인계 시점 브랜치:** `integration/final-demo-60hz-e2e`  
> **기반 문서:** [PR #142 Phase 1](HANDOFF_60HZ_UNIFIED_INTEGRATION.md) · [Phase 2 통합 청사진](HANDOFF_FINAL_DEMO_INTEGRATION.md) · [홈 실험 진단 요약](../../experiments/final_demo_integration/README.md)

---

## 0. 교육장 AI 즉시 착수 가이드 & 절대 규칙

이 문서는 **홈 데스크톱에서 진행 중이던 60 Hz GUI 최종 시연 7단계 통합 검증 세션을 중단 없이 이어받기 위해** 작성되었다. 아래 규칙과 경로 차이를 먼저 숙지한 뒤 Section 5의 실행 순서대로 바로 이어가라.

### 0.1 브랜치 보호 및 PR 규칙 (절대 준수)

1. **작업 브랜치는 반드시 `integration/final-demo-60hz-e2e`만 사용한다.**
2. **절대 건드리지 말아야 할 원격 브랜치/PR:**
   - `origin/integration/final-demo-verified` (`5ceb63f5`): 팀원(`CHOI-510`)이 작성 중인 Draft **PR #144** 브랜치다. 여기에 force-push하거나 추가 커밋을 Push하지 마라.
   - `origin/integration/60hz-unified-manipulation`: Phase 1 조작 100% 통과 기준선(**PR #142**, `5e99ced`)이다.
   - `main`: 보호 브랜치다. **PR 머지와 보호 브랜치 변경은 인간 PM 또는 지정 관리자만 수행한다 (`AGENTS.md`).**
3. **분기 구조 참고:** 본 브랜치(`af57cc1` → `9c30273..86de3ae` → 본 문서 커밋)와 PR #144(`af57cc1` → `1b0b755..5ceb63f`)는 모두 `af57cc1`에서 분기했다. 따라서 본 브랜치 PR(Draft)에도 PR #144와의 분기 사실과 미통합 항목을 명시하고, 최종 `main` 병합 순서는 인간 PM에게 맡긴다.

### 0.2 홈 데스크톱 vs 교육장 PC 환경 차이 & 경로 교체 체크리스트

홈 데스크톱(`dbwlghks321-MS-7D77`, Ryzen 5 7500F / RTX 4060 Ti 8GB)에서는 CPU/GPU 여건상 60 Hz GUI가 **`~0.16x ~ 0.20x` RTF**로 동작했으며, `run_final_demo.py`의 기본 경로가 홈 PC 절대경로로 들어 있다.

| 항목 | 홈 데스크톱 값 (현재 기본값) | 교육장 PC에서 해야 할 일 |
| --- | --- | --- |
| `DEFAULT_ISAAC_DIR` | `/home/dbwlghks321/Documents/Codex/2026-12-12/new-chat-2/isaacsim` | `--isaac-dir <경로>` 또는 `ISAAC_DIR=<경로>` 지정 (혹은 `tools/demo/run_final_demo.py` 기본값 검토) |
| `DEFAULT_VISION_PYTHON` | `/home/dbwlghks321/3rd_project_ws/envs/seg13/bin/python` | `--vision-python <경로>` 또는 `REPAIR_VISION_PYTHON=<경로>` 지정 (`ultralytics` 포함 Python) |
| `DEFAULT_TOOLBOX_WEIGHTS` | `/home/dbwlghks321/Downloads/shop_sets_weights_v2/toolbox_AB_seg_v2_best.pt` | `--toolbox-weights <경로>` 지정 |
| `DEFAULT_RETAIL_WEIGHTS` | `/home/dbwlghks321/Downloads/shop_sets_weights_v2/retail_3cls_seg_v2_best.pt` | `--retail-weights <경로>` 지정 |
| `DEFAULT_WEIGHTS` | `/home/dbwlghks321/3rd_project_ws/data/seg13/local_root/runs/local/final_yolo26s-seg_640_e55_color/weights/best.pt` | `--weights <경로>` 지정 |
| `DISPLAY` | `:1` | X 디스플레이 확인 후 필요 시 `DISPLAY=:0` 등으로 export |
| `ROS_DOMAIN_ID` | `138` (`--domain 138`) | 동일 PC 내 다른 ROS 스택과 겹치지 않는 도메인 번호 사용 |
| `ros-jazzy-rtabmap-odom` | **미설치** → `sensor_odom:=false` 강제 | 교육장 PC에 설치되어 있어도 **먼저 현재 검증된 `sensor_odom:=false`로 7단계 완주부터 끝낸 뒤**, 요청 시 `sensor_odom:=true lidar_icp:=true`를 별도 검증 |
| `/tmp/e2e_runs/*` | 홈 PC 로컬 외부 로그(6.4 MiB) | Git에 없으므로 교육장 PC에서 새로 생성된다 (정상) |

### 0.3 정적·빌드·단위 게이트 명령 (수시/커밋 전 필수 6종)

> **함정 1:** `robotics/repair_navigation/test` 등 ROS `pytest`는 반드시 워크스페이스를 `source` 한 뒤 **`PYTHONPATH="$PWD/isaacpjt/repair_shop:${PYTHONPATH:-}"`**를 포함해 실행해야 `physics_lidar_noise` 등 import 오류가 안 난다.  
> **함정 2:** `repair_bringup/test`는 상류 7건 기존 실패가 있어 전체 pytest 대상에서 제외하고 핵심 4개 테스트 묶음을 실행한다 (`./test.sh`가 컨트롤/커먼/GUI/DB를 별도 커버).

```bash
# 1) 워크스페이스 빌드 (12개 패키지)
./run.sh build

# 2) 컨트롤·공통·GUI·DB 단위/회귀 테스트 (source 없이 실행)
./test.sh

# 3) 주행·비전·Isaac 모듈 pytest (반드시 ROS 환경 source + PYTHONPATH 설정)
(source /opt/ros/jazzy/setup.bash && source .v2-build/install/setup.bash && \
 PYTHONPATH="$PWD/isaacpjt/repair_shop:${PYTHONPATH:-}" \
 pytest robotics/repair_navigation/test robotics/repair_vision/test \
        isaacpjt/repair_shop/test isaacpjt/repair_shop/toolbox_grasp/test_scan_geometry.py)

# 4) 장면-지도 정합 및 범퍼 경로 클리어런스 (교육장 Isaac python.sh 경로 사용)
(source ~/.pxr_env.sh && <ISAAC_DIR>/python.sh tools/layout/check_shop.py)

# 5) 실행 전 preflight 정적 검사
./run.sh check

# 6) 공백·개행 검사
git diff --check
```

---

## 1. 사용자 우선 시연 7단계 · 확정 의사결정(Q1~Q3) · 원커맨드 실행기

### 1.1 내일 시연 우선 검증 7단계 및 사용자 확정안

사용자가 요청한 최소 우선 시연 순서와 `ask_question`으로 확정한 3가지 구현 방침(`Q1=o2`, `Q2=o1`, `Q3=o1`)은 다음과 같다.

| 단계 | 시연 동작 | 사용자 확정 방침 & 코드 반영 상태 |
| :---: | --- | --- |
| **1** | 차량 1 (`car_1`)이 `lift_1`에 입고 | **반영 및 60 Hz 실측 다수 통과** — `_RollingMat(mu=0.02)`·말단 정차 보정·타임아웃 상향 완료 |
| **2** | `lift_1`에 공구상자 1개(`toolbox_A`) 요청 | **반영 및 60 Hz 실측 통과** — `WorkRequest(lift_1, [toolbox_A])` → `robot1` 배정·복도 진입 |
| **3** | 로봇 주행 중 차량 2 (`car_2`)가 `lift_2`에 입고 → **경로 위 이동 로봇 자동 피신** | **Q1(`o2`) 반영 및 60 Hz 실측 다수 통과** — PR #139의 '로봇 점유 시 차량 거절'을 확장해, `vehicle_route_lift2` 등 경로 구역을 밟고 있거나 향해 가는 활성 로봇을 `evacuation.py`로 `refuge_west`/`refuge_east`에 자동 대피시킨 뒤 차량 진입·해제 후 작업 자동 재개 |
| **4** | 대피했던 로봇의 `toolbox_A` 작업 완료 및 `charge_A` 복귀 | **코드 수정 완료 (`86de3ae`), 60 Hz 완주 실검증은 중단 지점부터 재개 필요** — 순차 단일 `NavigateToPose` + `nav2_omni_60hz` + `toolbox_direct_approach:=true` + `_goto2` arrived check 반영 완료 (Run 5에서 `-5.80, -0.02` 통과 후 `(3.9785, -3.8606)` 이동 중 사용자 중단) |
| **5** | `lift_2`에 재고박스 2개(`stock_box_l`, `stock_box_s`) + 공구상자 1개(`toolbox_B`) 요청 → 흡착 로봇 + 투핑거 로봇 동시 작업 및 완료 | **Q2(`o1`) 코드 반영, 60 Hz E2E 미실행 (`NOT TESTED`)** — 관제·GUI·Web에서 `[흡착 재고박스 1개 + 공구상자 1~2개]` 동시 요청을 허용하고 하드웨어별 분할 배정 구현(`e67ee27`). 시연은 **1차 `[stock_box_l, toolbox_B]` 동시(robot3 + 그리퍼 로봇)** → **2차 `[stock_box_s]` 연속 공급** 순서로 실행. *(1회 2박스 다중 적재는 미통합 명시 대상)*. **통과 후** `repair_common/config/manipulation/skills.yaml`의 `arm_path_surveyed: true` 해금 및 `--no-stock-validation` 재검증 예정 |
| **6** | `lift_1` 정리 로직 — 작업대 위에 랜덤 재배치/세워진 공구상자를 제자리(`tool_rack`)로 회수 | **Stage 2/6 코드 반영 완료 (`56aa91d`, `d0b332e`), 60 Hz E2E 미실행 (`NOT TESTED`)** — `OpsCommand(command='CLEANUP', workplace='lift_1')` 호출 시 `#137` `workbench_shuffle.py`로 `lift_1_tray` 물품을 랜덤 재배치한 뒤 스캔·회수해 `lift_1` 세션의 open handoff를 닫음 |
| **7** | `lift_2` 협동 범퍼(`front_bumper`) 운반 → 성공 후 `robot1`/`robot2` 충전소(`charge_A/B`) 복귀 | **Q3(`o1`) 코드 반영, 60 Hz E2E 미실행 (`NOT TESTED`)** — `cooperative_policy.yaml`/`locations.yaml`에 `lift_2` 협동 경로 구역(`[bumper_route_west, bumper_route_road, bumper_route_road_east, bumper_route_rack_2]`) 추가 완료 (`check_shop.py` 통과). `use_nav2: false` 비-Nav2 협동 운반 실행 후 `CHARGING` 복귀 확인. *(충돌/실패 시 `lift_1` 폴백 및 미허용 명시)* |

### 1.2 원커맨드 실행기 (`./run.sh final-demo` / `tools/demo/run_final_demo.py`) 사용법

사용자 요청("명령어 하나를 실행하면 Isaac Sim이 켜지고 적절한 타이밍에 동작들이 실행되도록")에 맞춰 [`run.sh`](../../run.sh)에 `final-demo` 서브커맨드를 추가하고 [`tools/demo/run_final_demo.py`](../../tools/demo/run_final_demo.py) (1,041 lines)를 구현했다. 단위 테스트 [`repair_common/test/test_final_demo_runner.py`](../../repair_common/test/test_final_demo_runner.py)가 CLI·준비체크·트리거·명령조립을 검증한다.

```bash
# 기본 실행 (60 Hz GUI Isaac Sim + PyQt5 관제 + Step 1~7 완주 후 창 유지)
./run.sh final-demo \
  --isaac-dir /path/to/isaacsim \
  --vision-python /path/to/python_with_ultralytics \
  --toolbox-weights /path/to/toolbox_AB_seg_v2_best.pt \
  --retail-weights /path/to/retail_3cls_seg_v2_best.pt \
  --weights /path/to/final_yolo26s-seg_640_e55_color/best.pt

# 완료/실패 시 자동으로 프로세스 그룹 종료 + 진단 산출물 저장 (교육장 1차 검증 권장)
mkdir -p /tmp/e2e_runs
./run.sh final-demo --exit-on-complete --domain 138 \
  --isaac-dir /path/to/isaacsim \
  --vision-python /path/to/python_with_ultralytics \
  --toolbox-weights /path/to/toolbox_AB_seg_v2_best.pt \
  --retail-weights /path/to/retail_3cls_seg_v2_best.pt \
  --weights /path/to/best.pt \
  --db-path /tmp/e2e_runs/tc_verify.db \
  --launch-log /tmp/e2e_runs/tc_verify_up.log \
  --telemetry-file /tmp/e2e_runs/tc_verify_telemetry.json \
  --report /tmp/e2e_runs/tc_verify_report.json \
  --measurements-csv /tmp/e2e_runs/tc_verify_measurements.csv
```

- **주요 CLI 플래그:**
  - `--domain` (기본 `ROS_DOMAIN_ID` 또는 `138`), `--gui / --no-gui` (기본 `--gui`), `--web / --no-web` (기본 `--no-web`), `--headless` (`isaac_args`에 `--headless` 추가).
  - `--stock-validation / --no-stock-validation` (기본 `True`; `skills.yaml arm_path_surveyed: true` 해금 전에는 `--stock-validation` 유지 필수).
  - `--keep-open` (기본, 7단계 성공 후 Isaac/GUI 창 유지) vs `--exit-on-complete` (완료 즉시 프로세스 그룹 `SIGINT→SIGTERM→SIGKILL` 정리).
  - `--no-launch`, `--start-step N`, `--end-step M` (이미 띄운 스택에 붙어서 Step N~M만 실행 가능).
  - `--ready-timeout` (기본 `300.0`s), `--settle-sec` (기본 `3.0`s), `--nav2-params-file` (기본 `robotics/repair_navigation/params/nav2_omni_60hz.yaml`).
  - `--measurements-csv`: 미지정 시 `$EXPERIMENT_RUN_DIR/measurements.csv`에 `(wall_s, sim_s, step, robot, x_m, y_m, state)` 시계열을 자동 저장한다.
- **`build_launch_command` / `build_launch_env`가 강제 주입하는 검증 파라미터:**
  - `layout:=solo host:=gpu_a robots:=robot1,robot2,robot3`
  - `sensor_odom:=false lidar_icp:=false sensor_freshness_sec:=2.5 forward_vision:=false vision_slowdown:=false`
  - `cooperative_transport:=true stock_validation:=true toolbox_direct_approach:=true toolbox_supply_only:=true apply_demo_inventory:=true`
  - `play_on_start:=true device:=cpu nav2_params_file:=.../nav2_omni_60hz.yaml`
  - `isaac_args:="--no-cctv --physics-lidar --sim-telemetry-file <path>"`
  - 환경변수: `REPAIR_ARM_WALL_TIMEOUT=240.0`, `REPAIR_DETECT_TIMEOUT=120.0`, `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`, `FASTRTPS_DEFAULT_PROFILES_FILE=$repo/fastdds_whitelist.xml`
- **자동 Pass 판정 조건:**
  - 각 Step 1~7 에러/타임아웃 없이 통과 + Step 2→3 전환은 `robot1` `MOVING` & `gt_xy[1] > -6.0` 확인 + Step 3에서 `saw_evac == True` & `car_2` `lift_2` 안착 확인 + Step 4 `lift_1` `toolbox_A` 세션 handoff 확인 + Step 5a `len(robots)==2 and 'robot3' in robots` 확인 + Step 6 `CLEANUP` 완료 후 `toolbox_A` handoff 종료 확인 + Step 7 참여 로봇 모두 `CHARGING` 복귀 확인 + **`lift_intrusions_count == 0`**.

---

## 2. `af57cc1` → `HEAD` 커밋 전체 히스토리 (18개 구현/수정 커밋)

Phase 1 기준선 `5e99ced`(Gate 0–4 100% 60 Hz 통과) 및 Phase 2 청사진 `af57cc1` 위에 아래 **18개 커밋**을 순서대로 적재해 `86de3ae`에 도달했으며, 이후 홈 실험 진단 및 본 인수인계 문서를 추가했다.

| 순서 | 커밋 SHA | 분류 | 제목 및 핵심 변경 파일/내용 |
| :---: | :---: | --- | --- |
| 1 | `9c30273` | Phase2 Stage 1 | **PR #134, #141, #143 병합 및 60Hz 흡착 컬럼 보정** — `stock_supply.py`, `suction_transfer.py`, `stock_retreat.py`, `transfer_geometry.py`, `skills.yaml` (`table_z_m: 0.45`, `column_offsets_x_m: [0.78, 1.06, 0.48]`), `robot.launch.py`, `up.launch.py`, `charge_return.py/xml`, `move_to_server.py`, `detect_server.py`, `nav2_validated_forward.yaml`, `multi_robot/*.yaml` (총 66개 파일) |
| 2 | `56aa91d` | Phase2 Stage 2 | **PR #137 병합 (정리 전 작업대 물품 랜덤 재배치)** — `workbench_shuffle.py`, `ops.py`, `run_sim.py`, `names.py` (10개 파일) |
| 3 | `bd2422f` | Phase2 Stage 3 | **PR #135 + #139 병합 (차량 바닥 유도선 및 경로 점유 인터록)** — `vehicle_guides.py`, `vehicle_interlock.py`, `equipment.py`, `reservations.py`, `equipment_link.py`, `equipment.yaml` (25개 파일) |
| 4 | `eb30a37` | Phase2 Stage 4 | **PR #140 병합 (작업자 확인 기반 팔 실패 수동 복구 `WAIT_OPERATOR`)** — `operator_recovery.py`, `OperatorRecovery.msg`, `scenario_fsm.py`, `runtime_preflight.py`, `worker_gui.py`, `app.js` (18개 파일) |
| 5 | `f72837b` | Phase2 Stage 5 | **PR #136 병합 (Stop/Play 세션 초기화 + 시연 초기 재고 자동 반영)** — `control_node.py` `apply_demo_inventory`, `db.py`, `demo_session.py`, `reset_database.py`, `demo_distributed.py`, `demo_timeline.py`, `SIM_RESTART_RUNBOOK.md` (28개 파일) |
| 6 | `d0b332e` | Phase2 Stage 6 | **리프트 회피 경유지·HMI 선택 게이팅·협동 바퀴 제어권·좌표 정합** — `corridor_waypoints.xml`, `charge_return.py`, `ops_view.py`, `worker_gui.py`, `app.js`, `coop_task_runner.py`, `retail_supply.py`, `locations.yaml` (12개 파일) |
| 7 | `d04e95a` | 정합/호환 | **단위·정적 검사 호환성 및 판매대 원거리 스캔 접근 보정** — `locations.yaml`, `retail_supply.py`, `clients.py`, `equipment.py`, `test_physics_lidar_payload.py`, `test_detect_service.py` (11개 파일) |
| 8 | `5ba2caa` | 60Hz 단일PC | **AMCL 정지 판정·센서 신선도·팔/비전 타임아웃·`toolbox_grasp` 변수 수정** — `terminal_alignment.py`(+단위테스트 9건), `drive_gate.py`, `arm_link.py`, `stock_retreat.py`, `toolbox_grasp/runtime.py` (`step` 미정의 수정), `clients.py`, `pick_place_server.py`, `up.launch.py` (13개 파일) |
| 9 | `e67ee27` | 시연 요구(Q1~3) | **차량 진입 시 이동로봇 자동 대피·`흡착1+공구상자1~2` 동시 요청·`lift_2` 협동 경로·충전소 후진 보정** — `equipment.py`, `evacuation.py`, `vehicle_interlock.py`, `scenario_fsm.py`, `ops_view.py`, `app.js`, `cooperative_policy.yaml`, `locations.yaml`, `nav2_validated_forward.yaml`, `test_control_guards.py` (14개 파일) |
| 10 | `762f545` | E2E 진단 #1 | **`VehicleInterlock` wall-clock 만료 기준 분리** — 0.2x RTF에서 정지 AMCL wall 간격(1.5~1.9s) 오탐 방지 (`pose_sim_time: true`, `max_pose_age_s: 1.5`, `max_pose_wall_s: 5.0`) |
| 11 | `140e804` | E2E 진단 #2 | **0.2x RTF 차량 진입/실행 타임아웃 상향** — `equipment.yaml` `vehicle_execution_timeout_s: 360.0`, `sim_config.yaml`/`equipment_link.py` `60.0`, `equipment.py` `420.0` |
| 12 | `abb7fa2` | E2E 진단 #3 | **60 Hz 차량 PhysX 정지마찰 데드존(`_RollingMat`, `mu=0.02`) 및 도크 말단 정차·자세 정렬 보정** — `equipment_link.py` + `test_isaac_links.py` 회귀 테스트 |
| 13 | `6d997c8` | E2E 진단 #4 | **0.18x RTF 대응 BT 재계획 주기(`5Hz→0.5Hz`)·통과 반경(`0.25m→0.75m`)·2단계 충전 복귀(`_two_stage_goal`)·`MoveTo` 타임아웃 상향** |
| 14 | `9c21e7a` | Run 1 & 러너 | **`PathAngleCritic` 정면 주행 복구·협동 타임아웃(`1800s/1740s/30s`)·원커맨드 실행기 `./run.sh final-demo` 초판 추가** (`tools/demo/run_final_demo.py`, `test_final_demo_runner.py`, `cooperative_bridge_server.py`) |
| 15 | `b472714` | Run 1→2 대응 | **60 Hz 전방향 프로필 `nav2_omni_60hz.yaml` 신규 추가 및 `nav2_validated_forward.yaml` PR #143 기준선 복원, 이동 타임아웃 `660.0s` 상향** |
| 16 | `7ec08d0` | Run 2→3 대응 | **통로·충전 경유지를 `NavigateThroughPoses`에서 순차 단일 `NavigateToPose` + `0.75 m` 조기 핸드오프(`_run_corridor_waypoint`)로 교체 및 MPPI 튜닝** (`test_move_to_modes.py` 95 passed) |
| 17 | `66c78af` | Run 3→4 대응 | **`toolbox_direct_approach:=true` & `REPAIR_ARM_WALL_TIMEOUT=240.0` 기본 연결, `pick_place`/`clients`/`runtime` 타임아웃 `540/600s` 상향, `tray_insert.py` `_goto2` 도착 판정 보완** |
| 18 | `86de3ae` | Run 4→5 대응 | **`run_final_demo.py` Step 2 복도 진입 대기 `deadline_corr` `180s → 300s` 상향** (`test_final_demo_runner.py` 3 passed) |

---

## 3. 60 Hz GUI E2E 디버깅에서 규명한 7대 근본 원인 · 해결책 · 교육장 주의점

### 3.1 `sensor_odom:=true` 폴백 시 `ekf_sensor.yaml` 드리프트 (`-20.57°` / `+0.91 m`)
- **현상:** 홈 데스크톱에 `ros-jazzy-rtabmap-odom`이 미설치되어 `sensor_odom:=true lidar_icp:=false`로 기동하면 `ekf_sensor.yaml`(휠 엔코더 + IMU 자이로만 융합, ICP 보정 없음)이 사용되며 Step 3~4 경과 시 `ekf yaw`가 `-20.57°` 틀어지고 `gt=(-1.977, -0.778)` 대비 `amcl=(-1.067, -0.783)`으로 `0.91 m` 편류가 누적되었다.
- **조치:** `sensor_odom:=false`, `lidar_icp:=false`, `--physics-lidar`(`ekf.yaml` + 실 LiDAR AMCL + 실 DriveGate)를 현재 기본 검증 프로필로 고정했다.

### 3.2 단일 PC `0.16x ~ 0.20x` RTF에서의 wall-clock vs sim-time 분리
- **현상:** 60 Hz Isaac GUI를 단일 PC에서 돌리면 sim 1초당 wall 5~6초가 소요된다. 정지 상태 AMCL 발행 간격이 wall 1.5~1.9s까지 벌어져 `VehicleInterlock`이 `pose stale`로 오탐했고, `car_1` 주행(sim 29.7s ≈ wall 160s)과 공구상자 파지/트레이 안착(sim ~55–65s ≈ wall >360s)이 기존 wall 타임아웃에 걸렸다.
- **조치:** `equipment.yaml`에 `pose_sim_time: true`, `max_pose_age_s: 1.5`, `max_pose_wall_s: 5.0` 분리 반영(`762f545`); 차량 `360/60/420s`(`140e804`); `MoveTo` `600/660s`(`9c21e7a`, `b472714`); `PickPlace`/`clients`/`runtime` `540/600s` + `REPAIR_ARM_WALL_TIMEOUT=240s`(`66c78af`); 협동 `1800/1740/30s`(`9c21e7a`); Step 2 `deadline_corr` `300s`(`86de3ae`).

### 3.3 60 Hz PhysX 차량 정지마찰 데드존(`_RollingMat`) 및 도크 말단 정렬
- **현상:** 60 Hz에서 차량 스폰 바퀴 마찰(`staticFriction=1.0`, `dynamicFriction=0.7`) 때문에 속도 제어 데드존에 걸려 `car_1`이 중간에 멈추며 타임아웃되었다.
- **조치:** `equipment_link.py`에 저마찰 `_RollingMat(mu=0.02)`와 도크 말단 거리·`yaw` 감속/정렬 보정(`abb7fa2`)을 추가해 이후 모든 Run(Run 1~5)에서 `car_1=(-1.901, 3.549, yaw=-90.00°)`, `car_2=(9.099, 3.549, yaw=-89.99°)`로 100% 정밀 안착했다.

### 3.4 `NavigateThroughPoses` 헤어핀 교착 + BT `5.0 Hz` 재계획 스래싱
- **현상:** `CorridorWaypoints` BT가 5.0 Hz로 경로를 재계산하며 `0.25 m` 정차 반경을 요구했고, `NavigateThroughPoses`가 `refuge_west(-5.26, 2.01)` → `(-5.80, -0.02)` → `toolbox_scan(5.68, -4.80)`의 180° 헤어핀 경유점을 `prune_distance 2.5m` 안에서 겹쳐 보며 Step 4에서 제자리 교착했다(Run 2 `(-4.584, -0.460)` 정체).
- **조치 (`6d997c8`, `7ec08d0`):**
  1. `move_to_server.py`가 multi-waypoint 경로(`corridor_waypoints` / `charge_return`)를 **`NavigateToPose` 순차 단목표**로 분해 실행한다.
  2. 중간 경유지는 `_run_corridor_waypoint`가 **GT 또는 AMCL 거리 `<= 0.75 m`** 진입 즉시 진행 중 Goal을 `cancel_goal_async`로 조기 종료하고 다음 Goal로 핸드오프한다 (`-5.80, -0.02` 0.75 m 통과 확인).
  3. 충전소 복귀(`_two_stage_goal`)는 `charge_*_wait` 정방향 접근 후 `charge_*` 후진(또는 omni) 도킹 2단계로 분리했다.

### 3.5 `nav2_validated_forward.yaml` 크롤링 vs 신규 `nav2_omni_60hz.yaml`
- **현상:** `nav2_validated_forward.yaml`로 Run 1을 돌렸을 때 Step 4 평균 속도가 `0.081 m/s`로 떨어져 600s 타임아웃되었다. PR #143 기준선은 보존(`b472714`)하고, 대신 신규 프로필 **`robotics/repair_navigation/params/nav2_omni_60hz.yaml`**을 분리 생성해 `PathAngleCritic(cost_weight: 6.0, mode: 0)`, `PreferForwardCritic(cost_weight: 3.0)`, omni `vy_max: 0.70`, `batch_size: 2000`, `iteration_count: 2`, `velocity_timeout: 0.5`로 튜닝했다(`7ec08d0`).

### 3.6 `toolbox_grasp` Step 4 `td_carry_up` 360s 타임아웃 (`toolbox_no_direct` 원인)
- **현상:** Run 3(`7ec08d0`)에서 Step 4 주행→YOLO(`conf=0.879`)→접근(`0.020 m`)→그리퍼 파지(`193.2/40.3 N`)→상승(`+0.104 m`)까지 모두 성공했으나 `tray_insert.py:td_carry_up` 도중 360s에서 끊겼다(`pending='toolbox_stop_unverifiable'`).
- **원인 & 조치 (`66c78af`):** (a) `run_final_demo.py`가 `toolbox_direct_approach:=true`를 안 넘기고 있었고(`scan` 단계 오버헤드), (b) `tray_insert.py` `_goto2`가 목표각 수렴(`pos <= tol`) 시에도 즉시 `'arrived'`를 반환하지 않고 `'running'`으로 끌려 전체 실행이 wall 360s를 넘겼다. `_goto2` arrived 판정 보완 + `toolbox_direct_approach:=true` + `pick_place`/`clients`/`runtime` 타임아웃 `540/600s` + `REPAIR_ARM_WALL_TIMEOUT=240.0` 반영 완료.

### 3.7 운영 함정 & 교육장에서 주시해야 할 잠재 리스크 3가지
1. **Nav2 컨테이너 좀비 프로세스 함정:** `up.launch.py`를 `Ctrl-C`/SIGKILL로 강제 종료한 뒤 `component_container_isolated`가 가끔 남아 다음 실행과 Domain/TF 충돌을 일으킨다. 재실행 전 반드시 `pgrep -af 'up\.launch\.py|isaacsim|component_container|control_node'`로 `CLEAN` 여부를 확인하라.
2. **[Step 4 주시] `toolbox_direct_approach:=true` 스캔 정합 여백:**
   - Run 3 로그 기준 `TOOLBOX_APPROACH toolbox_A nominal=(5.164, -7.305)`와 `locations.yaml`의 `toolbox_scan y=-4.80` 간 Y축 거리가 `2.505 m`다. 만약 교육장 첫 Step 4 실행에서 `toolbox_approach_outside_scan_envelope` 류의 접근 범위 거절이 발생하면 `isaacpjt/repair_shop/toolbox_grasp/runtime.py`의 스캔 허용 범위와 `locations.yaml` `toolbox_scan`↔`tool_rack` 좌표 여백을 우선 확인하라.
3. **[Step 5 주시] `arm_path_surveyed: false` 초기 설정:**
   - 현재 `repair_common/config/manipulation/skills.yaml:44`는 `arm_path_surveyed: false`로 설정되어 있어 `up.launch.py stock_validation:=true`에서만 흡착 박스가 허용된다. **사용자 확정안(Q2)에 따라 우선 `stock_validation:=true`로 Step 5를 1회 완주 검증한 뒤**, `skills.yaml`을 `arm_path_surveyed: true`로 바꾸고 `--no-stock-validation` 조건에서 Step 5를 1회 재확인한다.

---

## 4. 현재 검증 상태 상세 (실행 이력 · PR #134~#143 · HMI 게이팅)

### 4.1 60 Hz Isaac Sim GUI E2E 실행 상태표 (`experiments/final_demo_integration/README.md` 요약)

| 단계 | 내용 | 최신 실측 결과 | 근거 Run / 비고 |
| :---: | --- | --- | --- |
| Gate | `run.sh build`, `test.sh`, ROS/Isaac pytest, `check_shop.py`, `run.sh check`, `git diff --check` | **PASS** (인계 직전 `86de3ae` 코드 기준 6종 전부 통과) | 빌드 12 pkgs / `test.sh` **304 passed (28.27s)** / ROS+Isaac pytest **140 passed (70.87s)**(`repair_bringup/test` 제외) / `check_shop.py` 모두 통과 / `run.sh check` `PASS` |
| **Step 1** | `car_1 -> lift_1` 입고 | **PASS** (Run 1~5 연속 5회 통과) | Run 5: `160.2s wall / 29.77s sim`, `xy=(-1.901, 3.549)`, `yaw=-90.00°` |
| **Step 2** | `lift_1` `toolbox_A` 요청 & 복도 진입 | **PASS** (Run 1~5 연속 5회 통과) | Run 5: `194.7s wall / 36.23s sim`, `robot1` `gt=[1.618, -5.999]` |
| **Step 3** | `car_2 -> lift_2` 입고 & `robot1` 자동 대피 | **PASS** (Run 1~5 연속 5회 통과) | Run 5: `440.6s wall / 79.6s sim`, `refuge_west 0.032m / 0.012rad`, `car_2=(9.099, 3.549)` |
| **Step 4** | 대피 해제 후 `toolbox_A` 공급 + `charge_A` 복귀 | **진행 중 중단 (`66c78af`+`86de3ae` 미완주)** | Run 3(`7ec08d0`)에서 파지/상승까지 통과 후 `_goto2` 수정(`66c78af`). Run 5(`86de3ae`)는 `(-5.80, -0.02)` 조기 통과 후 `(3.9785, -3.8606)`에서 **교육장 이관 중단** |
| **Step 5** | `lift_2` 흡착(`L`,`S`)+투핑거(`toolbox_B`) 동시/연속 | **NOT TESTED** (`HEAD` 기준 미실행) | 교육장에서 1순위 실행 대상 (`[stock_box_l, toolbox_B]` → `[stock_box_s]`) |
| **Step 6** | `lift_1` 랜덤 재배치 + `CLEANUP` 정리 | **NOT TESTED** (`HEAD` 기준 미실행) | Step 4로 열린 `lift_1` `toolbox_A` 인계 세션 필수 선행 |
| **Step 7** | `lift_2` 협동 `front_bumper` 운반 + 충전 복귀 | **NOT TESTED** (`HEAD` 기준 미실행) | 충돌/실패 시 `lift_1` 폴백 및 PR 명시 필요 (`Q3`) |

### 4.2 PR #134 ~ #143 및 주요 선행 PR 통합 매핑

| PR | 제목 / 주제 | 상태 & 본 브랜치 반영 여부 |
| --- | --- | --- |
| **#111, #114, #132** | 공구상자 정리 · 트레이 스캔 · 60 Hz 공통 주기 | Phase 1(`5e99ced`, PR #142)에 이미 병합됨 (`HEAD` 조상) |
| **#134** (`CHOI-510`) | 검증 주행 & S/L 단건 흡착 공급 | **Stage 1 (`9c30273`)에 병합 완료** (원격 #134 Draft 유지) |
| **#135** (`hasangyeop02`) | 차량 이동 경로 바닥 유도선 | **Stage 3 (`bd2422f`)에 병합 완료** (#139 기반) |
| **#136** (`hasangyeop02`) | Stop/Play 시연 DB·스택 자동 리셋 (#138 포함) | **Stage 5 (`f72837b`)에 병합 완료** (`60 Hz Stop/Play` 재시작 실검증은 `NOT TESTED`) |
| **#137** (`CHOI-510`) | 정리 요청 전 작업대 물품 랜덤 재배치 | **Stage 2 (`56aa91d`)에 병합 완료** (`Step 6` E2E는 `NOT TESTED`) |
| **#139** (`CHOI-510`) | 차량 입출고 경로 점유 인터록 | **Stage 3 (`bd2422f`)에 병합 후 `e67ee27`에서 Q1 자동 대피 연동 확장** (`Step 3` 5회 실측 통과) |
| **#140** (`gy00014`) | 작업자 확인 기반 팔 실패 수동 복구 (`WAIT_OPERATOR`) | **Stage 4 (`eb30a37`)에 병합 완료** (`60 Hz E2E`는 `NOT TESTED`) |
| **#141** (`gy00014`) | 정면 주행 · 다중 로봇 주행 · LiDAR 보호영역 | **Stage 1 (`9c30273`)에 병합 완료** (+ `nav2_omni_60hz` 병행) |
| **#142** (`angry-cat55`) | 60 Hz 조작 검증(Gate 0–4) + Phase 2 청사진(`af57cc1`) | **본 브랜치 직접 조상** |
| **#143** (`gy00014`) | 충전소 경유지 기반 2단계 복귀 | **Stage 1 (`9c30273`) + `d0b332e`/`6d997c8`/`7ec08d0`에 반영 완료** |
| **#144** (`CHOI-510`) | `integration/final-demo-verified` (병렬 통합 Draft PR) | **원격 별도 진행 중 — 절대 덮어쓰지 말 것 (`af57cc1`에서 분기)** |

### 4.3 HMI 선택 게이팅 규칙 (`applications/repair_gui/repair_gui/ops_view.py` & `app.js`)
- `MULTI_PICK_ITEMS = {'toolbox_A', 'toolbox_B'}` / `SUCTION_SINGLE_ITEMS = {'stock_box_s', 'stock_box_l'}` / `RETAIL_SINGLE_ITEMS = {'engine_oil', 'washer_fluid', 'bulb_box'}`
- `item_selection_gate()`: 진열물품은 항상 1회 1품목 단건만 허용; 흡착 재고박스는 1회 최대 1개까지 선택 가능하며 **`toolbox_A/B`와 동시 선택 허용**.
- `cleanup_button_state()`: `toolbox_supply_only:=true`로 `feature.cleanup` 사유가 `'등록된 Pocket 공구상자 회수'`일 때, 선택된 정비구역 활성 세션 `handoffs`에 공구상자(`toolbox_A/B`) 인계가 존재해야 **정리(`CLEANUP`)** 버튼 활성화.
- 비활성 Ops 버튼(`capabilities.yaml`): `범퍼 폐기(feature.bumper_dispose=false)`, `워셔액 보충(feature.assist=false)`, `엔진오일 보충(feature.assist=false)`는 설계대로 비활성화 유지.

---

## 5. 교육장 PC 이어받기 실행 플레이북 (Step-by-Step)

### Step A — 브랜치 동기화 및 기본 게이트 확인
```bash
git fetch origin
git checkout integration/final-demo-60hz-e2e
git pull --ff-only origin integration/final-demo-60hz-e2e
# 충돌 없는 깨끗한 상태에서 Section 0.3의 6종 게이트(build, test.sh, ROS pytest, check_shop.py, check, diff --check) 실행
```

### Step B — `run_final_demo.py` 경로 오버라이드(또는 교육장 인자 전달) 후 1~7단계 E2E 완주 검증
1. 잔존 프로세스 정리: `pgrep -af 'up\.launch\.py|isaacsim|component_container|control_node'` → 아무것도 없어야 함.
2. Section 1.2의 `./run.sh final-demo --exit-on-complete ...` 명령을 교육장 Isaac/Vision/Weights 경로로 실행한다. (참고: UI/로봇 이동 관찰을 원하면 `--keep-open` 사용, 자동 리포트 수집은 `--exit-on-complete`가 깔끔함)
3. **단계별 예상 실패 포인트 및 즉시 대응:**
   - **Step 4에서 실패 시:**
     - `toolbox_approach_outside_scan_envelope` 에러가 보이면 `isaacpjt/repair_shop/toolbox_grasp/runtime.py:365` 전후 및 `locations.yaml` `toolbox_scan`↔`tool_rack` 거리 확인.
     - `_goto2` 이후 `PickPlace` 타임아웃이 또 뜨면 교육장 RTF 확인 후 `REPAIR_ARM_WALL_TIMEOUT` 또는 `tray_insert.py` 완료 로그(`[toolbox]`/`[arm_link]`) 점검.
   - **Step 5a (`[stock_box_l, toolbox_B]`) 실패 시:**
     - 배정이 2대가 아니거나 `robot3`이 포함 안 되면 `operations/repair_control/repair_control/scenario_fsm.py` 및 `capabilities.yaml` 확인.
     - 흡착(`stock_pick`) 실패 시 `isaacpjt/repair_shop/arm_skills/suction_transfer.py` & `suction/stock_retreat.py` 로그 확인(`cmd_vel_stock` 발행 및 `suction_contact` 도달 여부).
   - **Step 6 (`CLEANUP lift_1`) 실패 시:**
     - `ops(CLEANUP, lift_1)`가 거절되면 Step 4에서 `lift_1` 세션에 `toolbox_A` handoff가 닫혔거나 미등록된 것이므로 `status.sessions` 확인.
     - `workbench_shuffle.py` 재배치 후 YOLO 재검출 실패 시 `toolbox_AB_seg_v2_best.pt` 로그 확인.
   - **Step 7 (`front_bumper` → `lift_2`) 실패 시:**
     - `cooperative_policy.yaml`의 `lift_2` 경로(`bumper_route_road_east`, `bumper_route_rack_2`)에서 측면 운반 충돌/정체가 발생하면:
       1) 먼저 경로 폭/`locations.yaml` rect·dock 좌표 보정으로 해결 시도;
       2) 해결이 불가능하거나 시연 안정성 위험이 크면 사용자 확정안(Q3 `o1`)에 따라 **`lift_1` 협동 운반으로 폴백 검증**하고 `lift_2` 협동 미검증/제한을 PR에 명시한다.

### Step C — Step 5 통과 후 `arm_path_surveyed: true` 해금 및 재검증
1. `stock_validation:=true` 상태로 Step 1~7이 1회 이상 전부 `passed=True`로 통과하면,
2. [`repair_common/config/manipulation/skills.yaml`](../../repair_common/config/manipulation/skills.yaml)에서 `suction_single_box.arm_path_surveyed: true`로 변경한다.
3. `./run.sh final-demo --no-stock-validation --start-step 5 --end-step 7 ...` 또는 전체 Step 1~7 `--no-stock-validation`으로 1회 추가 검증한다. (단, GUI에서 `feature.cleanup`·재고 Validation UI 표시 영향 여부도 같이 확인)

### Step D — 최종 보고·실험 기록·PR 갱신 (병합 금지 유지)
1. 성공한 Run의 `report.json` 및 `measurements.csv`(또는 요약 지표)를 바탕으로 `experiments/final_demo_integration/`에 PASS 실험 보고를 추가한다.
   - **규칙 (`AGENTS.md`, `experiments/README.md`):** 가벼운 JSON/CSV/플롯/MD 보고서만 Git에 커밋하고, `.db`·대용량 원본 `up.log`는 외부 경로와 바이트 크기만 기록한다. `experiments/experiment_index.csv`는 PR 병합 전 일반 커밋에 섞지 않는다.
2. Section 0.3의 모든 6종 게이트(`./run.sh build`, `./test.sh`, ROS `pytest`, `check_shop.py`, `./run.sh check`, `git diff --check`)를 최종 트리에서 다시 통과한다.
3. `origin/integration/final-demo-60hz-e2e`에 커밋·Push하고, **Draft PR 본문(`.github/pull_request_template.md`)**의 검증 표·재현 절차·최종 판단을 업데이트한 뒤 사용자에게 완료 보고한다. *(PR 머지는 하지 않는다.)*

---

## 6. PR 및 사용자에게 반드시 명시해야 할 미검증 · 미통합 항목

아래 8개(및 Step 4~7 현시점 미완주) 항목은 홈 데스크톱 릴레이 종료 시점까지 **미검증(`NOT TESTED`) 또는 미통합** 상태이며, Draft PR 본문 6절·7절·9절 및 향후 추가 요청 검증 백로그에 빠짐없이 남겨야 한다.

1. **[최우선 실검증 이관]** `HEAD`(`86de3ae`+) 기준 **Step 4 완주** 및 **Step 5(`stock_box_l`+`toolbox_B`→`stock_box_s` + `arm_path_surveyed: true` 해금 재검증) · Step 6(`CLEANUP lift_1` 랜덤 재배치 정리) · Step 7(`lift_2` 협동 범퍼 운반 및 충전소 복귀)** 완주 검증 (`NOT TESTED` at handoff).
2. **`sensor_odom:=true` + `lidar_icp:=true` 조합:** 홈 데스크톱에 `ros-jazzy-rtabmap-odom` 미설치로 미검증 (`sensor_odom:=true lidar_icp:=false` 폴백 시 `ekf_sensor.yaml` `-20.57°` 드리프트 확인됨).
3. **전방 비전 감속 (`forward_vision:=true`, `vision_slowdown:=true`):** 홈 환경에 `yolo11n.pt` 미배치로 `false` 고정 실행 (`NOT TESTED`).
4. **1회 요청 2박스 다중 흡착 적재:** 사용자 Q2(`o1`)에 따라 이번 범위에서 의도적 제외 (`[stock_box_l + toolbox_B]` 동시 후 `[stock_box_s]` 연속 공급으로 대체).
5. **진열물품 3종(`engine_oil`, `washer_fluid`, `bulb_box`) 관제(`repair_control`) E2E 재검증:** Gate 2 조작은 PR #142(`5e99ced`)에서 통과했으나 Phase 2 관제 연동 후 E2E 재실행은 `NOT TESTED`.
6. **#140 작업자 확인 기반 팔 실패 수동 복구(`WAIT_OPERATOR`) 60 Hz E2E:** 코드·단위 테스트는 Stage 4(`eb30a37`)에서 통합되었으나 60 Hz GUI E2E 시나리오에서의 수동 승인/재시도 흐름은 `NOT TESTED`.
7. **#136 Isaac Stop/Play 자동 세션 리셋 & 멀티 PC(`pc_a`/`pc_b`) 분산 실행 60 Hz E2E:** 코드 통합은 Stage 5(`f72837b`) 완료, 실제 멀티 PC·Stop/Play 사이클 60 Hz 검증은 `NOT TESTED`.
8. **웹 관제(`web:=true`) 60 Hz E2E & 미구현 Ops 버튼 3종:** `applications/repair_web` 게이팅 로직 반영 및 단위 검사 외 60 Hz 실브라우저 E2E는 `NOT TESTED`; `범퍼 폐기(feature.bumper_dispose)`, `워셔액 보충(feature.assist)`, `엔진오일 보충(feature.assist)` 버튼은 의도적 비활성 유지.

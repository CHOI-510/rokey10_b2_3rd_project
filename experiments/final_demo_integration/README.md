# Final Demo 60 Hz GUI Integration — 홈 데스크톱 진단 실험 보고

- **작성 시각:** 2026-12-18 (KST)
- **브랜치:** `integration/final-demo-60hz-e2e` (홈 작업은 `integration/final-demo-verified` 로컬 `af57cc1` → `86de3ae`에서 수행 후 새 브랜치로 분리; 원격 PR #144 브랜치 `origin/integration/final-demo-verified` `5ceb63f` 미수정)
- **목적:** Phase 1(`5e99ced`, 60 Hz 조작 Gate 0–4) 위에 Phase 2 PR(#134–#143) 및 사용자 우선 시연 7단계를 60 Hz Isaac Sim GUI 실물리 환경에서 통합·검증하고, 단일 PC(~0.16–0.20x RTF)에서 드러난 물리·내비게이션·인터록·팔 타이밍 병목을 수정한 경과와 미검증 항목을 기록한다.
- **인덱스 정책 안내:** `experiments/README.md` 규정에 따라 `experiments/experiment_index.csv`는 PR 병합 전(일반 Run 커밋)에 수정하지 않았다.

## 1. 실험 환경 및 공통 조건

| 항목 | 실제 관측값 |
| --- | --- |
| 호스트 | `dbwlghks321-MS-7D77` |
| OS / 커널 | Ubuntu 24.04 (`Linux 7.0.0-38-generic x86_64`) |
| CPU | AMD Ryzen 5 7500F 6-Core Processor (12 스레드) |
| RAM | 30 GiB (+ Swap 8.0 GiB) |
| GPU / 드라이버 | NVIDIA GeForce RTX 4060 Ti (8188 MiB) / `580.196.07` |
| ROS 2 / RMW / Domain | ROS 2 Jazzy / `rmw_fastrtps_cpp` (`fastdds_whitelist.xml`) / `ROS_DOMAIN_ID=138` |
| 시뮬레이터 | Isaac Sim 5.1.0 (60 Hz 물리, `--no-cctv --physics-lidar`, GUI `DISPLAY=:1`) |
| 단일 PC 실측 RTF | 약 `0.16x ~ 0.20x` (예: sim 30s ≈ wall 160s) |
| 비전 환경 | `REPAIR_VISION_PYTHON=.../envs/seg13/bin/python`, `device=cpu`, `toolbox_AB_seg_v2_best.pt`, `retail_3cls_seg_v2_best.pt`, `final_yolo26s-seg_640_e55_color/best.pt` |
| 센서 모드 | `sensor_odom:=false`, `lidar_icp:=false` (`ros-jazzy-rtabmap-odom` 미설치로 `ekf.yaml` + PhysicsLidar + AMCL 사용), `forward_vision:=false`, `vision_slowdown:=false` |

## 2. 실행 이력 요약 (홈 데스크톱 60 Hz 실측 6건)

> 코드(`86de3ae`) 기준 6종 정적·빌드·단위 게이트 통과 확인: `./run.sh build` 12 pkgs, `./test.sh` **304 passed (28.27s)**, ROS/Isaac pytest(`robotics/repair_navigation/test`, `robotics/repair_vision/test`, `isaacpjt/repair_shop/test`, `toolbox_grasp/test_scan_geometry.py`, `repair_bringup/test` 제외) **140 passed (70.87s)**, `check_shop.py` 모두 통과(`shop.pgm`/`shop_collision.pgm` 불일치 0칸, `lift_1_tray`/`lift_2_tray` 범퍼 클리어런스 0.34 m), `./run.sh check` `PASS`, `git diff --check` 0.

| Run ID | Git SHA | 조건 / 프로필 | 통과 단계 | 실패·중단 지점 | 핵심 측정값 및 원인 규명 → 반영 커밋 |
| --- | --- | --- | --- | --- | --- |
| `run_20261218T020026Z_s6_interlock_probe` | `5ba2caa`~`762f545` | Scenario 6 수동 하네스 (`ekf.yaml`, `nav2_validated_forward`) | S6-1(`lift_1_bonnet` 도착), S6-2(`car_1` 입고 거부 인터록), `robot1` `charge_A` 복귀 시도 | `s6_3` Return 타임아웃(`sim=106.07s`) | `lift_1_bonnet` `pos=0.088 m / yaw=0.003 rad`, `car_1` 경로 점유 거부 확인, `charge_A` 접근(`[-8.366, -8.213]`) 후진 정체 → BT 주기·2단계 충전 복귀(`6d997c8`)·마찰 데드존(`abb7fa2`)·차량 타임아웃(`140e804`) 개선 |
| `run_20261218T032701Z_ekf_sensor_fallback` | `6d997c8` | `sensor_odom:=true`, `lidar_icp:=false` (`ekf_sensor.yaml`) + `run_final_demo` 전신 수동 스크립트 | Step 1(`car_1`), Step 2(`T001`), Step 3(`car_2` + `refuge_west` 대피) | Step 4 `T001` 운반 실패(`wall 934.27s / sim 159.87s`) | `ros-jazzy-rtabmap-odom` 미설치 폴백으로 바퀴 오도메트리/IMU 자이로 드리프트(`ekf yaw -20.57°`, GT `(-1.977, -0.778)` vs AMCL `(-1.067, -0.783)`, +0.91 m 오차) → `run_final_demo` 기본값을 `sensor_odom:=false` + `ekf.yaml`로 고정(`9c21e7a`) |
| `run_20261218T065942Z_step4_crawl_validated_fwd` | `9c21e7a` | `./run.sh final-demo`, `sensor_odom:=false`, `nav2_validated_forward.yaml` | Step 1(`157.79s w / 29.72s s`), Step 2(`65.35s w / 12.45s s`), Step 3(`478.12s w / 87.63s s`) | Step 4 `/robot1/move_to` 타임아웃(600s) | Step 4 복귀 중 정면+조기 핸드오프 부재로 평균 속도 `0.081 m/s` 크롤링(최종 `(-1.162, -2.303)`), 리프트 침범 0건 → `nav2_omni_60hz.yaml` 신규 추가 및 타임아웃 660s 상향(`b472714`) |
| `run_20261218T072535Z_omni_step4_thru_deadlock` | `b472714` | `./run.sh final-demo`, `nav2_omni_60hz.yaml` v1 + `NavigateThroughPoses` | Step 1(`159.34s w / 29.67s s`), Step 2(`138.34s w / 25.98s s`), Step 3(`297.92s w / 54.18s s`) | Step 4 `toolbox_scan` 이동 정체 실패 | `refuge_west(-5.26, 2.01)`→`(-5.80, -0.02)`→`toolbox_scan` 180° 헤어핀이 `prune_distance 2.5m` 안에서 겹쳐 `robot1`이 `(-4.584, -0.460)`에서 멈춤 → `CorridorWaypoints`를 순차 단일 `NavigateToPose` + `0.75 m` 조기 핸드오프로 교체 및 MPPI 튜닝(`7ec08d0`) |
| `run_20261218T080433Z_toolbox_no_direct_360s` | `7ec08d0` | `./run.sh final-demo`, 순차 `NavigateToPose` + `nav2_omni_60hz` v2 | Step 1(`159.33s w / 29.73s s`), Step 2(`151.86s w / 28.48s s`), Step 3(`382.04s w / 69.53s s`), Step 4 주행+YOLO+파지+리프트 | Step 4 `/robot1/pick_place` 360s 타임아웃(`tray_insert`) | `toolbox_scan` 도착(`0.015 m / -0.013 rad`), YOLO `toolbox_A` 검출(`conf=0.879`), `tool_rack` 정차(`0.020 m / 0.006 rad`), 그리퍼 파지 성공(`193.2/40.3 N`), 리프트(`+0.104 m`)까지 성공 후 `toolbox_direct_approach:=false` 및 `_goto2` 완료 판정 미흡으로 `td_carry_up`에서 360s 만료(`toolbox_stop_unverifiable`) → `toolbox_direct_approach:=true`, `pick_place`/`clients`/`runtime` 540~600s 상향, `_goto2` arrived check 추가(`66c78af`) |
| `run_20261218T093301Z_interrupted_86de3ae` | `86de3ae` | `./run.sh final-demo --exit-on-complete`, `deadline_corr=300s` | Step 1(`160.2s w / 29.77s s`), Step 2(`194.7s w / 36.23s s`, `gt=[1.618, -5.999]`), Step 3(`440.6s w / 79.6s s`, `refuge_west 0.032m / 0.012rad`, `car_2=(9.099, 3.549) yaw=-89.99°`) | Step 4 진행 중 **사용자 요청으로 정상 중단(ABORTED)** | Step 4 복귀 중 `Corridor waypoint (-5.80, -0.02)` 조기 통과 후 `(3.9785, -3.8606)` (`sim_time=201.95s`) 지점에서 교육장 이관 준비를 위해 깨끗이 종료·아카이브 |

## 3. 시뮬레이션 시간 · 실물리 · 미검증 항목 구분

- **시뮬레이션 물리 기준:** 위 6건은 모두 Isaac Sim 5.1.0 **실물리(60 Hz, `--physics-lidar`, real YOLO-seg `toolbox_AB_seg_v2_best.pt`)** 환경에서 실행되었다. 단위 테스트(`./test.sh`, `pytest`)는 **Mock/CPU/정적 테스트**이며, 실로봇 하드웨어는 **NOT TESTED**다.
- **NOT TESTED (교육장 이관 후 필수 실검증 대상):**
  1. 현재 `HEAD`(`86de3ae` 이후 본 PR 브랜치) 기준 **Step 4 완주 → Step 5(흡착 `stock_box_l` + 공구상자 B 동시 공급 → `stock_box_s` 연속 공급 → `skills.yaml arm_path_surveyed: true` 해금 후 `--no-stock-validation` 재검증) → Step 6(`CLEANUP lift_1` 랜덤 재배치 정리) → Step 7(`lift_2` 협동 범퍼 운반 및 충전소 복귀)** 완주 검증.
  2. `sensor_odom:=true` + `lidar_icp:=true` (`ros-jazzy-rtabmap-odom` 설치 PC 실주행)
  3. `forward_vision:=true`, `vision_slowdown:=true` (`yolo11n.pt` 설치 PC 전방 사람/장애물 감속)
  4. 단일 요청 2박스(`stock_box_l + stock_box_s` 1회 요청) 다중 적재 적입 제어 통합
  5. 진열물품 3종(`engine_oil`, `washer_fluid`, `bulb_box`) `repair_control` E2E 재검증 (Gate 2는 #142에서 60 Hz 단독 검증 완료)
  6. `#140` `WAIT_OPERATOR` 작업자 확인 수동 복구 UI 60 Hz E2E
  7. `#136` Isaac Stop/Play 자동 세션 리셋 + 멀티 PC(`pc_a`/`pc_b`) 60 Hz E2E
  8. `web:=true` 웹 관제 60 Hz E2E 및 미구현 ops 버튼 3종

## 4. 외부 대용량 원본 로그/DB 보관 위치 (홈 데스크톱 로컬)

> 주의: 아래 파일은 홈 데스크톱(`dbwlghks321-MS-7D77`) 로컬 `/tmp/e2e_runs/`에 보관되어 있으며 **Git에 커밋되지 않았고 교육장 PC로 자동 공유되지 않는다.**

| 파일 경로 (홈 데스크톱 `/tmp/e2e_runs/`) | 크기 (bytes) | 수정 시각 (KST) | 용도 |
| --- | ---: | --- | --- |
| `s6_1_summon_bonnet.json`, `s6_2_car_reject.txt`, `s6_3_charge_return.json`, `e2e_verify.db*` | 5,179 / 178 / 5,546 / 436,536 | 2026-12-18 02:00~02:06 | Scenario 6 인터록 프로브 로그·DB |
| `failed_ekf_sensor_steps2_4.json`, `failed_ekf_sensor_up.log` | 7,955 / 868,427 | 2026-12-18 03:27:01 | `ekf_sensor.yaml` 드리프트 진단 로그 |
| `demo_step1_car1.json`, `demo_steps2_4.json`, `demo_7step.db*` | 4,856 / 8,092 / 597,176 | 2026-12-18 03:30~04:09 | 수동 1~4단계 재시도 로그·DB |
| `failed_step4_crawl_measurements.csv`, `_report.json`, `_up.log` | 197,956 / 4,882 / 907,573 | 2026-12-18 06:59:42 | `nav2_validated_forward` Step 4 600s 타임아웃 |
| `failed_omni_step4_measurements.csv`, `_report.json`, `_up.log` | 180,115 / 4,878 / 892,756 | 2026-12-18 07:25:51 | `nav2_omni_60hz` v1 헤어핀 정체 실패 |
| `failed_toolbox_no_direct_measurements.csv`, `_report.json`, `_up.log` | 243,942 / 5,042 / 987,672 | 2026-12-18 08:04:36 | Step 4 팔 `td_carry_up` 360s 타임아웃 |
| `interrupted_86de3ae.db`, `_telemetry.json`, `_up.log` | 110,592 / 1,817 / 843,361 | 2026-12-18 09:33:01 | 사용자 요청 중단(`86de3ae`, Step 4 이동 중) |

## 5. 재현 명령

```bash
cd /home/dbwlghks321/orca/workspaces/ws_cobot3_pjt/final-demo-verified
./run.sh build
./test.sh
./run.sh final-demo --keep-open
```
*(교육장 PC에서는 `--isaac-dir`, `--vision-python`, `--toolbox-weights`, `--retail-weights`, `--weights` 또는 `ISAAC_DIR`, `REPAIR_VISION_PYTHON` 환경변수를 교육장 경로로 지정)*

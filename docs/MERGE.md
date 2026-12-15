# 통합 절차 (12/11 0.5차 · 12/14 1차 · 12/15 2차)

> **기록 문서 (12/15 이전 기준).** 장소 이름 · 좌표 · 실행 명령이 지금과 다를 수 있다. 현재 실행은 [SETUP](SETUP.md) · 구현 · 검증 상태는 [로드맵](ROADMAP.md#지금까지) · 장소는 [OPS_CONFIG](OPS_CONFIG.md).

> 이 문서는 통합 이전의 진행·검증 기록이다. 현재 상태는 [PR #51 통합 상태](PR51_BASELINE.md) · [실행 매뉴얼](PR51_RUNBOOK.md)를 참고한다.

## ★ 1차 (12/14 월 오전) · 지금 목표

처음 세팅 · 실행 방법은 [SETUP.md](SETUP.md).

**시나리오** (관제 설계도 그대로): 로봇 4대 충전소 spawn → GUI 에서 lift_1 에 **부품A + 드라이버** 요청 →
배터리 순 2대 출동 (robot1 · robot2) → 각자 stock / tool_rack 에서 **인식 → 실제 파지** → lift_1_tray 에 놓기 → **작업장 옆 대기 칸에서 WAITING** (동기화 ①) →
작업 ASSISTING → GUI 정비 완료 → **같은 2대**가 트레이에서 폐부품 · 드라이버 회수 → waste · tool_rack 에 놓기 → 충전소 복귀 (동기화 ②) → SUCCESS.
실패 처리는 관제 규칙 (MOVE 재시도 · PICK 재인식 · 단계 타임아웃).

| | 0.5차 (12/11 · 완료) | 1차 (12/14) |
|---|---|---|
| 로봇 | robot1 1대 | 4대 spawn · robot1 · robot2 동시 출동 |
| 비전 | fake | **진짜 Detect** (손목 D455 → base_link 좌표) |
| 파지 | 소환 (`grasp_mode: attach` · teleport) | **실제 파지** (`physics` · 장면 속 실제 물체 위치) |
| 놓기 | 로봇 기준 고정 offset | 장면의 트레이 · 공구정리대 · 폐기물 저장소 prim |
| 놓은 뒤 | 충전소 복귀 · 정비 완료 때 로봇 재배정 (축소판) | **작업장 옆 대기** · 정비 완료 때 같은 로봇이 회수 (원래 설계) |
| 품목 | 스패너로 드라이버 대신 | 부품A · 드라이버 · 폐부품 |

### 파트별 할 일 · 완료 기준 (주말 각자 · 본인 PC 에서 확인 후 PR)

| 누구 | 범위 | 할 일 | 완료 기준 |
|---|---|---|---|
| **지환** · 팔 · 비전 | `repair_manipulator` · `repair_vision` · Isaac 팔 (`arm_link.py` · `arm_motion.py` · `sim_config.yaml` 의 `grasp_mode` · `arm` · `items` · `place_targets`) | ① 손목 D455 → `/robotN/wrist_cam/{rgb,depth,camera_info}` 발행 (복제 로봇도 robotN 으로) ② `detect_server.py` 진짜 구현 (YOLO 등 → `robotN/base_link` PoseStamped · 미검출 실패 반환) ③ `grasp_mode: physics` + 실제 물체 위치에서 집기 · 놓을 곳 prim 기준 놓기 ④ Detect 좌표를 팔까지 넘기는 방법 확정 (`arm_cmd` 형식이 바뀌면 [INTERFACES](INTERFACES.md) 수정 · 은정 리뷰) ⑤ Isaac 재시작 시 `arm_cmd` id 대응 · `_HOME` 을 라이다 위로 | 집 PC robot1 한 대: 진짜 주행 + 진짜 팔 + 진짜 비전 + 관제로 `driver` 한 사이클 SUCCESS → 이어서 `part_A` (폐부품 회수 포함) SUCCESS |
| **우현** · 주행 | `repair_navigation` · Nav2 params · `locations.yaml` 좌표 | ① robot1 · robot2 namespace Nav2 (`pc_a.launch.py robots:=robot1,robot2` · AMCL 초기 위치는 launch 가 충전소로 넣어 줌 → 복제 로봇에서 측위 확인) ② robot1 · robot2 동시 주행 · 서로 회피 ③ `stock` · `waste` · `*_wait` 실제 좌표 (지금 임시값) + 작업장 **대기 칸 2개** `lift_1_park_1` · `_2` (지금 임시 좌표) ④ 라이다 자기 팔 필터 → collision_monitor 재활성 ⑤ 작업장 출발 버벅임 · tool_rack 정차 거리 | `fake_manip:=true` 로 robot1 · robot2 가 stock / tool_rack → lift_1_tray → 충전소를 **동시에** MoveTo 성공 · `./test.sh` 통과 · (여유) `robots:=robot1,robot2,robot3,robot4` 4대 동시 · GPU 부하 기록 |
| **상엽** · 환경 · 에셋 | `isaacpjt` 장면 · 스폰 · 에셋 · `repair_equipment` | ① 4대 복제 spawn 확인 (로봇별 토픽 분리 · `/clock` 하나 · GPU 부하) ② 장면에 실제 물체 배치: 부품A (stock) · 드라이버 (ToolTable) · 폐부품 (트레이) ③ 놓을 곳 prim: lift_1 트레이 · 공구정리대 · 폐기물 저장소 → 경로를 `sim_config.yaml` 에 ④ 드라이버 에셋 (지금 스패너로 대신) · 지환님과 2F-140 파지 확인 ⑤ **장비**: 리프트 2대 장면 배치와 `equipment_link.py` 연결 · 차량 입출고 · [장비 문서](EQUIPMENT.md) | ①~④ 장면을 열면 4대 + 물체 + 놓을 곳 prim, 지환님이 그 prim 으로 집기 · 놓기 성공 (먼저) · ⑤ GUI 버튼으로 Isaac 리프트가 오르내림 |
| **은정** · 관제 | `repair_control` · `gui` · `web` · `bringup` · `common` | ~~⓪ 작업장 옆 대기 모드 · 로봇별 AMCL 초기 위치 · `pc_a robots:=` · 장비 수동 조작 (관제 · GUI · CLI · fake · bridge)~~ (12/12 완료) ~~① 관제 재시작 시 미완료 작업 정리 (0.5차 T001 고아) ② PICK 재시도 간격 · 재인식 (지금 1 초 안에 2회 끝남)~~ (12/12 완료) ~~③ 하트비트 없는 로봇 OFFLINE 표시~~ (12/12 완료 · 액션 서버 기준) ~~④ 배터리 모델 · `robots.yaml` 1차 값~~ (12/12 완료) ⑤ 재고 최소치 알림 | `./test.sh --smoke` + 통합 장면에서 2대 동시 시나리오 · GUI 와 웹 상태 일치 |

### 통합 장면 USD 규칙

- 통합 장면 `isaacpjt/repair_shop/assets/environment_setting_robot1_nav_05.usd` 와 에셋 USD 는 **git 에 있다** (클론만 하면 열림 · 머티리얼 일부는 Isaac 클라우드라 인터넷 필요).
- 장면 USD 는 바이너리라 **git 병합이 안 된다.** 고치기 전에 단톡 공지 · 한 번에 한 사람. 가능하면 장면 대신 `sim_config.yaml` · 코드 (`graphs.py` · `spawn.py`) 로 바꾼다.
- 새 에셋은 장면 기준 상대경로 (`tools/collect_scene.py`) · 파일 하나 100 MB 이하. 1차부터 `.gitignore` 가 USD 를 막지 않는다 (`*_spawn.usda` 만 제외).

### 집 PC 단독 테스트 (robot1 한 대)

본인 파트만 진짜, 나머지는 fake 로 관제까지 한 사이클 돌려 본다. 한 PC 라 `local`. 도메인은 기본 136 (같은 네트워크에 팀원이 있으면 모든 터미널에 본인 번호 · `ROS_DOMAIN_ID=<ID> run_isaac.sh`).

```bash
# 0. (선택 · 커밋 X) 가볍게: sim_config.yaml 의 spawn_from_config: false → robot1 만 뜸
# 1. Isaac — 기본 ~/isaacsim (다르면 ISAAC_DIR=<경로> 를 앞에)
isaacpjt/repair_shop/run_isaac.sh                      # 창 뜨면 Play → 팔 접히는지 확인
# 2. robot1 주행 + 팔 (실제 파지는 로봇이 진짜로 물체 앞에 서야 하므로 주행도 진짜)
source setup_env.sh a local
ros2 launch repair_bringup robot.launch.py ns:=robot1                 # 주행만 볼 땐 fake_manip:=true
# 3. 비전 (구현 전엔 use_fake:=true)
ros2 launch repair_bringup pc_c.launch.py
# 4. 관제 + GUI
ros2 launch repair_bringup pc_b.launch.py
ros2 run repair_control cli request driver --robots robot1             # 또는 GUI: 드라이버만 체크 · robot1 지정
```

- 대기 칸(`lift_1_park_*`) 좌표가 아직 임시라 벽 · 물체와 겹칠 수 있다. 우현님 좌표가 들어오기 전엔 `locations.yaml` 의 `scenario.after_deliver: return` 으로 바꿔서 테스트 (커밋 X).
- 로봇을 지정하지 않으면 관제가 robot2 까지 배정한다 → robot2 서버가 없으면 그 단계는 실패. 단독 테스트는 **robot1 지정**.
- Isaac 재시작 = 2 ~ 4 도 재시작 (시뮬 시간 초기화). `arm_cmd` 를 손으로 보낼 땐 `t-1 pick driver` 처럼 관제와 안 겹치는 id.

---

## 통합 날 절차 (매번 공통)

### 전날까지

- [ ] 각자 본인 줄 완료 기준(위 표)까지 확인하고 PR → main 머지. 인터페이스가 바뀌었으면 단톡 공지.
- [ ] 상엽 · 우현: 장면과 `locations.yaml` 좌표 대조 · 지환: 손목 카메라 · TF · 파지 확인.
- [ ] 각자 `./test.sh` · `./test.sh --smoke`. 아직 진짜가 안 되는 파트는 통합 날 fake 로 ([테스트](TESTING.md)).

### 모든 PC 같은 커밋 · 클린 빌드

```bash
cd ~/3rd_project_ws/src/repair_project
git switch main && git pull --ff-only
git rev-parse --short HEAD                       # 세 PC 가 같은 값인지 서로 확인
cd ~/3rd_project_ws && rm -rf build install log  # 예전 인터페이스 빌드가 남지 않게
source src/repair_project/setup_env.sh a         # PC A=a · PC B=b · PC C=c
```

유선 IP 가 `fastdds_whitelist.xml`(10.10.0.1~5)에 있는지, `ROS_DOMAIN_ID=136` 인지 확인. 실행 순서는 [SETUP 「3-3. 통합」](SETUP.md).

### 기능 하나씩 진짜로 바꾸기

전부 fake 로 한 사이클 → 아래 순서로 하나씩 진짜로. 막히면 그 launch 만 fake 로 되돌리고 계속.

| 순서 | 진짜로 | 실행 | 통과 조건 |
|---|---|---|---|
| 1 | Isaac (상엽) | `run_isaac.sh` → Play | 4대 spawn · `/robotN/scan` · `/clock` 하나 · 팔 접힘 |
| 2 | 주행 (우현) | `pc_a.launch.py robots:=robot1,robot2 fake_manip:=true` | 2대 동시 MoveTo 성공 · `amcl_pose` |
| 3 | 팔 (지환) | `fake_manip` 빼고 다시 | `arm_cmd` → 실제 집기 · 놓기 성공 |
| 4 | 비전 (지환) | `pc_c.launch.py` (use_fake 빼기) | Detect 가 `robotN/base_link` 좌표 반환 · 그 좌표로 집기 |
| 5 | 관제 · 화면 (은정) | `pc_b.launch.py web:=true` | GUI · 웹 상태 일치 · 한 사이클 SUCCESS · DB 이력 |
| (선택) | 장비 (상엽) | `fake_equipment.launch.py real:=lift_1,lift_2` | GUI 버튼으로 Isaac 리프트 오르내림 |

```bash
ros2 action send_goal /robot1/move_to repair_interfaces/action/MoveTo '{x: 0.0, y: 3.0, yaw: 1.57}'
ros2 service call /vision/detect repair_interfaces/srv/Detect '{robot_id: robot1, item: part_A}'
ros2 action send_goal /robot1/pick_place repair_interfaces/action/PickPlace '{mode: 1, item: part_A, preset: tray}'
ros2 run repair_control cli status
```

### 통합 중 규칙

- **Isaac 을 재시작하면 robot.launch · 관제도 재시작** (시뮬 시간이 초기화됨).
- `arm_cmd` 를 손으로 보낼 땐 `t-1 pick driver` 처럼 관제(`<세션>-<번호>`)와 안 겹치는 id. 같은 id 는 Isaac 이 한 번만 실행.
- `initialpose` 는 로봇이 충전소에 있지 않을 때만.
- 취소 · 비상정지 뒤 팔이 **접힌 게 확인 안 되면** 그 로봇은 FAILED 로 멈추고 주행하지 않는다 (알림 "팔 상태 확인 필요"). Isaac 화면에서 팔을 확인한 뒤 GUI 에서 **소환**하면 해제된다.
- 통합 시험 기록을 따로 두려면 `pc_b.launch.py db_path:=/tmp/repair_integration.db`.
- 막힌 지점 · 원인 · 해결은 이슈로 (라벨 `fix`) → 발표 트러블슈팅 자료.

## 2차 이후

전체 그림 · 실현 가능성은 [ROADMAP.md](ROADMAP.md) (비전 3종 · MoveIt · 협동 · RMF).
관제 쪽 미리 해 둔 것: 장비 수동 조작(리프트 1 · 2 · 차량 2대) · 정비구역 상태 · 입출고 규칙 · `require_vehicle` → [장비](EQUIPMENT.md).
Isaac 쪽 남은 것 (상엽): 차량 `VehicleMotion` · 건물 밖 주차 자리 좌표.

## 기록 · 0.5차 (12/11 · 성공)

robot1 한 대 · 스패너 · **소환 방식(attach) 팔** · fake 비전 · 트레이에 두고 복귀하는 축소판으로
GUI 요청 → tool_rack pick → lift_1_tray place → 복귀 → 정비 완료 → 회수 → SUCCESS 한 사이클.
(이름은 0.5차, 팔이 소환 방식이라 팀 내부적으론 0.3차)

통합하며 바꾼 것
- 팔: 시작 · 매 pick/place 뒤 home(주행 자세)으로 접고 응답 · 주행 중 공구가 그리퍼를 따라감 (`run_sim.py`)
- 소환 위치: 루트 prim 대신 움직이는 `base_link` 기준 (`arm_link.py`)
- Nav2: collision_monitor Stop 끔(임시) · 라이다 0.8 m 이내 점 제외 · 속도 0.8 m/s · 회전 1.5 rad/s (`nav2_params.yaml`)
- 관제 MoveTo 타임아웃 300 s · inventory 에 wrench · driver/wrench 모두 스패너 USD

그때 남긴 TODO 는 전부 위 「1차」 표로 옮겼다 (라이다 팔 필터 · 출발 버벅임 · arm_cmd id · 실제 Detect · robot2 · robots.yaml).

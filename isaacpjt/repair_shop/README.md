# repair_shop · 정비소 장면

> [PR #51 통합 상태](../../docs/PR51_BASELINE.md) · [실행 매뉴얼](../../docs/PR51_RUNBOOK.md)

PC A GPU. `run_sim.py` 가 Isaac 앱과 ROS 2 Bridge 확장을 열고 `sim_config.yaml` 을 읽어 장면을 연다.
ROS 쪽 `setup_env.sh` 를 source 한 터미널과 분리한다.
`assets/environment_setting_robot1_nav_05.usd`를 먼저 배치한다.
기본 실행은 GUI를 열며 `--headless`를 주면 창 없이 실행한다.
저장된 RTX LiDAR 그래프는 `/robot1/scan`을 발행한다.
`odom → base_link` TF와 필터 odometry는 ROS의 EKF가 발행한다.

```bash
cd ~/3rd_project_ws/src/repair_project
isaacpjt/repair_shop/run_isaac.sh                     # 통합 (도메인 136)
ROS_DOMAIN_ID=138 isaacpjt/repair_shop/run_isaac.sh   # 단독 테스트 · Isaac 이 다른 곳이면 ISAAC_DIR=...
```

| 파일 | 역할 | 담당 |
|---|---|---|
| `sim_config.yaml` | 장면 파일 · 로봇 prim · 품목 prim · 놓을 곳 prim · 팔 설정 | 우현(env · robots) · 상엽(items · place_targets prim) · 지환(grasp_mode · arm) |
| `tool_setup.py` | 원본 USD를 바꾸지 않고 ToolTable에 도구 prim 생성 | 네 도구 좌표와 로봇별 매핑은 [공구정리대 배치](../../docs/TOOL_TABLE.md) |
| `spawn.py` · `clone_spawn.py` | `env_usd` 장면 열기 · robot1 을 robot2~4 로 복제 (`<원본>_spawn.usda` · git 제외) | 상엽 |
| `graphs.py` | 로봇별 ROS2 그래프 생성 (`build_graphs: true` 일 때만 · 0.5차는 장면에 저장된 그래프 사용) | 우현 |
| `wrist_cam_bridge.py` | Detect 처리 중(`wrist_cam/observe`)에만 팔을 관측 자세로 옮기고 RGB-D 발행 | 지환 |
| `arm_link.py` | `/robotN/arm_cmd` 받기 → pick/place 단계 진행 → `arm_result` 보내기 · attach 처리 | 지환 |
| `arm_motion.py` | **실제 팔 · 그리퍼 움직임** — `goto()` · `gripper()` · `home()` 세 개 (0.5차는 상엽님이 대신 채움) | **지환** |

## 1차 (12/14) 에서 바뀌는 것

- `grasp_mode: attach` → `physics` · `items` 를 `{prim: ...}` (장면 속 실제 물체) 로 · `place_targets` 를 장면 prim 으로 → 아래 「나중」 절이 1차 목표다
- 장면에 부품A · 드라이버 · 폐부품과 트레이 · 공구정리대 · 폐기물 저장소 prim 배치 (상엽) · 손목 카메라 그래프 (지환)
- 파트별 할 일 · 완료 기준 · 집 PC 단독 테스트: [docs/MERGE.md 「1차」](../../docs/MERGE.md)

## 0.5차 통합 방식 = 소환 (장면을 꾸미지 않는다 · 기록)

- 장면은 **우현 장면(우리맵) 하나** 그대로. 로봇 · ROS2 그래프(scan · odom · tf · cmd_vel)가 이미 들어 있다
- **pick**: 팔이 **로봇 기준 고정 위치** (`items.driver.pick_offset`, 기본 앞 0.6 m 바닥)로 내려가 그리퍼를 닫는 순간,
  공구가 그리퍼 안으로 **소환**되어 붙는다. 장면에 공구 prim 이 없으면 `usd` 로 만들고, `usd` 도 없으면 작은 상자로 대신한다
- **place**: 로봇 기준 고정 위치 (`place_targets.*.offset`)에 내려놓는다
- 로봇 기준이라 우리맵에서 로봇이 어디에 어느 방향으로 서든 상엽 연습 자세 그대로 움직인다
- 파지 물리는 쓰지 않는다 (`grasp_mode: attach`). 실제 위치에서 집기 · 마찰 파지는 나중에 (설정만 바꾸면 됨)

통합에 필요한 것은 **딱 네 가지**:

| 무엇 | 어디 | 누구 |
|---|---|---|
| 우현 장면 USD 파일 | `env_usd` (`assets/` · 12/11 git 에 포함) | 우현 |
| 장면 속 robot1 루트 prim 경로 | `robots[0].prim` (Stage 트리에서 확인) | 우현 |
| 그리퍼 끝 prim 경로 · 그리퍼 자세 | `robots[0].tcp_prim` · `arm.grasp_quat` (연습 때 값) | 상엽 |
| 팔 · 그리퍼 움직임 | `arm_motion.py` 의 `goto` · `gripper` · `home` | 상엽 |

필요하면 `pick_offset` · `place_targets.*.offset` 을 상엽 연습 자세(로봇 앞 몇 m, 높이)에 맞춘다.

## 1차: 장면 속 실제 위치에서 집기

`items.driver` 를 `{prim: /World/items/driver}` 로 바꾸면 팔이 장면 속 공구 위치를 읽어 간다 (`teleport` · `pick_offset` 없이).
놓을 곳도 `place_targets.tray: {prim: /World/lift_1/tray}` 처럼 장면 prim 으로 바꿀 수 있다 (모양 있으면 윗면, 빈 Xform 이면 그 높이 기준).

## arm_motion.py 구조 (0.5차 상엽 작성 · 1차부터 지환)

지금 쓰는 pick 테스트 스크립트의 코드를 옮긴다. 세 메서드 모두 **한 프레임 분량만 하고 바로 반환**:

| 메서드 | 입력 | 반환 |
|---|---|---|
| `goto(pos, quat)` | TCP 목표 월드 위치 (m) · 자세 (w, x, y, z) | `'running'` / `'done'` (도착 1 cm 이내) / `'fail'` |
| `gripper(close)` | True 닫기 · False 열기 | `'running'` / `'done'` |
| `home()` | 주행용 접은 자세 | `'running'` / `'done'` |

그리퍼 자세는 `sim_config.yaml` 의 `arm.grasp_quat` — **로봇이 보는 방향 기준** (상엽 테스트에서 로봇이 +x 를 볼 때 쓴 값 그대로). TCP 프레임은 `robots[].tcp_prim`.

## 혼자 확인 (ROS 터미널 · 같은 ROS_DOMAIN_ID)

```bash
ros2 topic echo /robot1/arm_result
ros2 topic pub --once /robot1/arm_cmd std_msgs/String '{data: "t-1 pick driver"}'
ros2 topic pub --once /robot1/arm_cmd std_msgs/String '{data: "t-2 place tray"}'
ros2 topic pub --once /robot1/arm_cmd std_msgs/String '{data: "t-3 pick driver"}'
ros2 topic pub --once /robot1/arm_cmd std_msgs/String '{data: "t-4 place rack"}'
ros2 topic pub --once /robot1/arm_cmd std_msgs/String '{data: "t-4 stop"}'      # 동작 중단 → "t-4 fail stopped"
```

실패 이유: `pick_prim_not_found` · `item_prim_not_found` · `place_prim_not_found` · `tcp_prim_not_found` (경로 확인) · `timeout_<단계>` (단계가 sim 35 s 또는 wall 90 s 안에 안 끝남) ·
`not_holding` · `already_holding` · `unknown_item` · `unknown_preset` · `busy` · `grasp_lost` (physics 모드) ·
`home_failed` · `stop_home_failed` (동작 뒤 20 s 안에 접지 못함 → 팔 확인 전 주행 금지)

통합 장면 · 에셋 USD 는 git 에 있다 (`assets/` · `facility/repair_equipment/asset/`). 새 에셋은 상대경로로 (`tools/collect_scene.py`) · 장면 USD 는 고치기 전에 공지.
# PhysX LiDAR 거리 노이즈

`run_isaac.sh --physics-lidar --physics-lidar-noise-sigma 0.02`처럼 설정한다.
sigma 단위는 m이며 기본값 `0`은 기존 scan을 그대로 유지한다. 유한하고
센서 유효 거리 범위 안에 있는 측정값에만 영평균 Gaussian noise를 더한다.
noise 후 범위를 벗어난 측정은 `+inf`로 바꾸고 기존 invalid 측정은 보존한다.
이 옵션은 PhysX LiDAR에만 적용한다. sigma 튜닝과 실제 센서 분포 적합은
GPU_VALIDATION_PENDING이다.

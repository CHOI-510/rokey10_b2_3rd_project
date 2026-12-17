# System V2 최종 시연 실행 가이드

Draft [PR #144](https://github.com/CHOI-510/rokey10_b2_3rd_project/pull/144)의 검증 표와 아래 검증 기록을 먼저 확인한다. 현 데스크탑에서는 `rtabmap_odom`을 격리해 준비한 뒤 Headless 관제가 시작됐고, 첫 공구상자 요청은 `toolbox_scan` 이동 시간 초과로 종료됐다. 장면·팔·협동 운반의 기존 60 Hz 단독 시험 근거는 [Phase 1 인수인계](HANDOFF_60HZ_UNIFIED_INTEGRATION.md)에 있다.

## 동일 SHA 및 Jazzy 준비

PM이 PR 검토·승인 및 GitHub 병합을 담당한다. 병합 전 리허설은 다음 명령으로 Draft의 검토된 SHA를 새 작업공간에 가져온다. 병합 뒤에는 PM이 공유한 main의 병합 SHA와 `REF=main`을 사용한다. 세 PC에서 같은 SHA를 확인한다.

```bash
WS="$HOME/repair_final_demo_ws"
REF=integration/final-demo-verified
mkdir -p "$WS/src"
git clone --branch "$REF" https://github.com/CHOI-510/rokey10_b2_3rd_project.git "$WS/src/repair_project"
cd "$WS/src/repair_project"
git fetch origin "$REF"
read -r -p 'PM이 공유한 시연 Git SHA: ' DEMO_SHA
git merge-base --is-ancestor "$DEMO_SHA" FETCH_HEAD && git switch --detach "$DEMO_SHA"
git rev-parse HEAD
source /opt/ros/jazzy/setup.bash
rosdep check --from-paths repair_common repair_bringup operations robotics applications --ignore-src --rosdistro jazzy
ros2 pkg prefix rtabmap_odom
./run.sh build --packages-skip repair_openrmf
source .v2-build/install/local_setup.bash
```

의존성이 누락되면 운영 담당자가 [환경 설정](../SETUP.md)의 패키지를 준비한다. `rtabmap_odom`은 기본 LiDAR ICP 런치에 필요하다. 인터페이스 변경이 포함되므로 이전 워크스페이스 overlay를 source한 터미널에서 실행하지 않는다.

Isaac 담당 PC에서 Isaac Sim 5.1과 Jazzy bridge를 확인한다. GPU A는 전방 주행 비전, GPU B는 조작 비전에 같은 Jazzy 호환 비전 Python을 지정한다. 단일 PC에는 모든 설정이 필요하다. 모델 경로는 각 호스트의 승인된 체크포인트로 지정한다.

```bash
export ISAAC_DIR="$HOME/isaacsim-5.1.0"
test -x "$ISAAC_DIR/python.sh" && test -d "$ISAAC_DIR/exts/isaacsim.ros2.bridge/jazzy/lib"
export REPAIR_VISION_PYTHON="$HOME/pr51_vision_venv/bin/python"
export REPAIR_TOOLBOX_WEIGHTS="$HOME/toolbox_AB_seg_v2_best.pt"
export REPAIR_RETAIL_WEIGHTS="$HOME/retail_3cls_seg_v2_best.pt"
"$REPAIR_VISION_PYTHON" -c 'import rclpy, torch, ultralytics; print(torch.cuda.is_available())'
test -f "$REPAIR_TOOLBOX_WEIGHTS" && test -f "$REPAIR_RETAIL_WEIGHTS"
# Nav2와 전방 비전이 실행되는 호스트에서
export REPAIR_NAV_VISION_WEIGHTS="$HOME/robot_models/navigation/yolo11n.pt"
printf '%s  %s\n' 5e6a5da93ca59e94880834edeb41cd0a8c0e10df3cfc520df0ce4b0a75b2e648 "$REPAIR_NAV_VISION_WEIGHTS" | sha256sum -c -
```

흡착 검증 세션에는 검증용 S/L 체크포인트를 GPU 비전 호스트에 준비해 `REPAIR_STOCK_BOX_WEIGHTS`로 지정한다. 일반 시연은 S/L 작업 경로 검증 게이트를 적용한다. 범퍼 분할 모드를 쓰는 Isaac 호스트에서는 승인된 분할 체크포인트와 비전 Python을 연결한다.

```bash
export COBOT3_SEG13_PYTHON="$HOME/pr51_vision_venv/bin/python"
read -r -p '범퍼 분할 체크포인트 절대 경로: ' COOP_SEG_WEIGHTS
export COOP_SEG_WEIGHTS
test -x "$COBOT3_SEG13_PYTHON" && test -f "$COOP_SEG_WEIGHTS"
```

## 단일 데스크탑

격리 도메인 예시는 197이다. 로컬 DDS 프로필을 사용한다. 한 번에 Isaac 세션 한 개를 실행하며, P0 리허설에서는 `--robots 3`을 `--robots 1`로 바꿔 시작할 수 있다.

```bash
export ROS_DOMAIN_ID=197
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/tools/integration/fastdds_loopback_only.xml"
./run.sh system --layout solo --robots 3 --headless --demo --no-demo-timeline-reset \
  --gui --web --toolbox-slots --toolbox-direct-approach --cooperative-transport
```

Headless는 시작 시 자동 Play한다. GUI Isaac의 Stop/Play를 시험하려면 위 명령에서 `--headless --no-demo-timeline-reset`을 빼고 새 세션을 띄운다.

## GPU 노트북 A/B와 관제 PC

각 PC의 유선 주소는 `deploy.yaml`과 DDS whitelist에 맞춘다. A는 `10.10.0.1`, B는 `10.10.0.2`, 관제 PC는 `10.10.0.3`이다. 각 PC에서 동일 도메인을 사용하고 세 프로세스를 기동한 다음 A의 Isaac에서 Play한다.

```bash
export ROS_DOMAIN_ID=136
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/fastdds_whitelist.xml"
# 아래 세 줄 중 자신의 PC에 해당하는 한 줄 실행
./run.sh system --layout three --host gpu_a --robots 3 --demo --toolbox-slots --toolbox-direct-approach --cooperative-transport
./run.sh system --layout three --host gpu_b --robots 3 --demo --toolbox-slots
./run.sh system --layout three --host ops --robots 3 --demo --toolbox-slots --toolbox-direct-approach --gui --web
```

A는 Isaac·Nav2·팔 실행기, B는 비전, 관제 PC는 관제·DB·관리자 GUI·Web을 맡는다. Web은 단독 실행에서 `http://localhost:8080`, 분산 실행에서 `http://10.10.0.3:8080`에 접속한다. rosbridge 기본 포트는 9090이다.

```bash
source /opt/ros/jazzy/setup.bash
source .v2-build/install/local_setup.bash
ros2 run repair_control cli status
ros2 topic echo /control/status --once --field inventory
ros2 topic hz /clock
```

`Ready`, 로봇별 위치·충전 대기, 초기 재고 A/B 각각 4개를 확인한다. Pause→Play는 세션을 유지한다. Stop→Play는 시연용 DB의 이전 세대를 백업하고, 장면·예약·작업자 복구 상태와 DB 재고를 초기화한다. 분산 실행은 관제·비전 종료 확인 메시지 뒤 A에서 Play한다.

## 공정별 요청 및 확인

가능하면 GUI·Web에서 작업장을 먼저 고르고 아래와 같은 품목을 선택한다. CLI는 같은 관제 경로를 재현한다. 단건들은 하나씩 요청하고 완료 상태를 확인한다. 서로 다른 작업장의 요청으로 동시 주행을 확인한다.

```bash
ros2 run repair_control cli request toolbox_A --workplace lift_1 --robots robot1
ros2 run repair_control cli request toolbox_A toolbox_B --workplace lift_2 --robots robot1,robot2
ros2 run repair_control cli done lift_1
ros2 run repair_control cli ops CLEANUP --workplace lift_1
ros2 run repair_control cli request engine_oil --workplace lift_1
ros2 run repair_control cli request washer_fluid --workplace lift_1
ros2 run repair_control cli request bulb_box --workplace lift_2
ros2 run repair_control cli ops REQUEST --items front_bumper --workplace lift_1
ros2 run repair_control cli equip car_1 enter lift_1
ros2 run repair_control cli equip lift_1 raise
ros2 run repair_control cli equip lift_1 lower
ros2 run repair_control cli equip car_1 exit parking_1
```

공구상자는 공급 후 세션 인계를 확인한다. 회수 시 작업대 재배치와 재검출, 최초 슬롯 복원, 재고 증가, 충전 복귀를 확인한다. 진열품은 단건이며 작업대 빈자리와 충전 복귀를 확인한다. 범퍼는 제3 로봇 대피, 두 로봇의 메카넘 운반·복귀, 복귀 후 AMCL을 확인한다. 차량은 경로 점유 중 접수 거부, 주행 중 로봇 이동 예약 차단, 도착 뒤 해제를 확인한다. 범퍼 폐기·보충·일반 물품 폐기는 비활성이다.

S/L은 별도 Headless 검증 세션에서 `--stock-validation`을 추가한다. 관제가 가용 품목으로 표시한 뒤 다음 명령을 한 개씩 실행한다.

```bash
ros2 run repair_control cli request stock_box_s --workplace lift_1 --robots robot3
ros2 run repair_control cli request stock_box_l --workplace lift_2 --robots robot3
```

## 정지, 복구 및 종료

```bash
ros2 run repair_control cli estop on
read -r -p '취소할 Task ID: ' task_id
ros2 run repair_control cli cancel "$task_id"
# 작업자 및 장비 안전 확인 후
ros2 run repair_control cli estop off
ros2 run repair_control cli status
```

팔 실패에서 `WAIT_OPERATOR` 배너가 보이면 실제 물체와 팔 상태를 확인하고 GUI/Web의 복구 메뉴에서 수동 성공 또는 중단을 선택한다. 이동 재개 전에 현재 적재 상태와 예약을 확인한다. 정상 종료는 활성 작업 종료 확인 후 단일 런처에 Ctrl+C를 보낸다. 분산 세션은 A의 Stop 후 관제·비전 종료 확인을 기다린 뒤 각 호스트 런처를 종료한다.

검증 증거와 재개 명령은 [최종 통합 검증 기록](FINAL_DEMO_VALIDATION.md)에 있다.

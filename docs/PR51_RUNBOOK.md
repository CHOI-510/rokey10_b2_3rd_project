# PR #51 실행 매뉴얼

> **기록 문서 (12/15 이전 기준).** 장소 이름 · 좌표 · 실행 명령이 지금과 다를 수 있다. 현재 실행은 [SETUP](SETUP.md) · 구현 · 검증 상태는 [로드맵](ROADMAP.md#지금까지) · 장소는 [OPS_CONFIG](OPS_CONFIG.md).

[통합 상태와 검증 범위](PR51_BASELINE.md) · [팀장 실측 보고](../experiments/pr51_integration/run_20261215_teamlead_robot1/report.md)

## 설치와 외부 파일

[기본 설치](SETUP.md)에 따라 ROS 2 Jazzy와 워크스페이스를 준비한다. Isaac 터미널은 시스템 ROS를 source하지 않는다. 설치 위치는 `ISAAC_DIR`로 지정한다. 실행기는 미지정 시 `~/isaacsim`을 사용하고 설치 아래 `python.sh`와 `exts/isaacsim.ros2.bridge/jazzy/lib`를 사용한다.

```bash
git clone --depth 1 --filter=blob:none --sparse \
  https://github.com/CHOI-510/rokey_cobot3.git ~/rokey_cobot3_assets
git -C ~/rokey_cobot3_assets sparse-checkout set asset
export COBOT3_SEG13_ASSET="$HOME/rokey_cobot3_assets/asset"
```

| 파일 | 통일 환경 참조 |
|---|---|
| `drill.usda` | `sim_config.yaml`의 driver, SEG13 에셋 루트 |
| `socket_wrench.usda` | socket_wrench, SEG13 에셋 루트 |
| `spanner_Wrench.usda` | wrench, 저장소 `facility/repair_equipment/asset` (`assets.yaml`) |
| `Front_Bumper.usd` | 범퍼, 저장소 `facility/repair_equipment/asset` (`assets.yaml`) |
| `Sonata_Maintenance_V5.usda` | 장비 에셋 디렉터리, 리프트 및 재질 참조 |
| `assets/environment_setting_robot1_nav_05.usd` | 기본 장면, Isaac repair_shop 기준 |

에셋 경로는 [assets.yaml](../repair_common/config/assets.yaml) 이름으로 정한다. 저장소 에셋이 없으면 바로 실패하고, SEG13 에셋(drill · socket_wrench)만 위 폴더에서 찾는다. 참조 에셋의 하위 리소스도 원래 구조를 유지한다. 원본 누락 시 드릴 등에 물리 proxy box가 생성될 수 있다. 이 경우 YOLO 미검출 및 형상 차이에 따른 물리 파지 실패가 가능하다. 가중치 `best.pt`는 별도 팀 공유본이며 시험에 사용한 에셋 및 가중치 해시는 미제공이다.

비전용 Python 3.12 환경에서 보고된 버전은 numpy 1.26.4, scipy 1.11.4, opencv-python 4.11.0.86, setuptools 79.0.1, torch 2.15.0+cu132, ultralytics 8.4.238이다. 해당 환경에서 Jazzy `rclpy`와 `cv_bridge`를 불러올 수 있어야 한다. torch 빌드는 팀 환경에 맞는 배포처에서 확보한다. 모델은 Segmentation이며 클래스는 spanner, socket_wrench, drill, bulb, front_bumper, rear_bumper, rear_left_tire, rear_left_rim, hood, front_left_door, engine_cover, right_engine_rail, radiator_core다. 관제 `driver`는 YOLO `drill`에 대응한다.

## RTX 2060 단일 PC 재현 구성

각 터미널을 프로젝트 루트에서 시작한다. Isaac 전용 터미널에서 다음을 실행한다. `ISAAC_DIR`과 에셋 경로는 설치 위치에 맞춘다. `--no-render`를 생략해 손목 영상을 유지한다.

```bash
export ISAAC_DIR="$HOME/isaacsim"
export COBOT3_SEG13_ASSET="$HOME/rokey_cobot3_assets/asset"
export ROS_DOMAIN_ID=143
export ISAAC_LOG_PATH="$(mktemp /tmp/pr51-isaac.XXXXXXXX)"
echo "$ISAAC_LOG_PATH"
isaacpjt/repair_shop/run_isaac.sh --environment unified --robots robot1 \
  --headless --play-on-start --sim-telemetry-file "${ISAAC_LOG_PATH}.json"
```

ROS 터미널에서는 각 PC 역할에 맞게 빌드·환경 설정을 한 번 수행한 뒤 새 셸에서 Jazzy와 빌드된 `install/setup.bash`를 source한다. 아래 환경은 각 ROS 터미널에 적용한다. `setup_env.sh` 사용 시 도메인이 136으로 설정되므로 이후 143을 다시 지정한다.

```bash
export ROS_DOMAIN_ID=143
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/fastdds_whitelist.xml"
```

터미널별로 실행한다.

```bash
ros2 launch repair_bringup pc_a.launch.py robots:=robot1
```

```bash
export YOLO_WEIGHTS="$HOME/models/best.pt"
test -r "$YOLO_WEIGHTS" &&
  ros2 run repair_vision detect_server --ros-args -p weights:="$YOLO_WEIGHTS" \
    -p device:=cpu -p 'depth_fallback:="off"'
```

`off`를 내부 따옴표 없이 전달하면 Boolean으로 해석되어 문자열 파라미터 타입 오류가 난다. Depth fallback은 품목 식별을 보장하지 않는다. 명시적으로 끄려면 직접 실행한다. `pc_c.launch.py`에는 `weights`, `device`, `use_fake` 인자가 있다.

```bash
TEST_DIR="$(mktemp -d /tmp/pr51-test.XXXXXXXX)"
echo "$TEST_DIR"
ros2 launch repair_bringup pc_b.launch.py robots:=robot1 \
  move_backend:=reservations gui:=true db_path:="$TEST_DIR/repair.db"
```

GUI 표시 환경을 준비한다. 필요 시 `web:=true`로 PC B의 작업자 Web을 시작한다. 장비 수동 운용 모드와 안전 조건은 [장비 문서](EQUIPMENT.md)를 참고한다.

## 공용 GPU의 분산 실행

PC A는 Isaac 및 Nav2·팔, PC B는 관제·GUI·시험 DB·선택 Web, PC C는 비전 모델과 검출 노드를 실행한다. 위 블록을 PC별로 나누고 세 PC에 같은 커밋을 빌드한다. 합의된 도메인과 FastDDS를 사용한다. 유선 IP와 DDS 설정은 [설치 문서](SETUP.md)를 확인한다. 다중 로봇 시험은 A의 Isaac `--robots`, A와 B의 `robots:=` 목록을 일치시키고 [GPU 점검](GPU_BRINGUP_CHECKLIST.md)부터 수행한다. 이 분산 구성의 PR #51 실제 재실행은 미확인이다.

## 관측과 종료

```bash
ros2 run repair_control cli status
ros2 action list -t
ros2 topic hz /robot1/wrist_cam/rgb
ros2 topic hz /robot1/wrist_cam/depth
ros2 run repair_control cli request driver --robots robot1
# GUI 또는 status에서 ASSISTING 및 실제 ID 확인 후 실행
ros2 run repair_control cli done T001
ros2 run repair_control cli status
```

손목 카메라 토픽은 bag에 넣지 않는다. 영상과 `hz` 는 Detect 처리 중에만 나오며 구독만으로는 팔이 움직이지 않는다.
요청 없이 보려면 `wrist_cam/observe`(Bool `true`)를 `-r 5` 로 발행하며, 팔이 관측 자세로 펴지므로 로봇이 정지해 있을 때만 `rqt_image_view`가 설치된 ROS 셸에서 두 이미지 토픽을 선택해 확인하고 바로 닫는다. 작업 전후 bag과 Isaac 로그를 보관한다.

```bash
ros2 bag record /clock /control/status /robot1/arm_cmd /robot1/arm_result \
  /robot1/amcl_pose
# 별도 ROS 도메인의 관측용 노드에서 BAG_DIR을 실제 기록 경로로 지정
ros2 bag play "$BAG_DIR"
```

주행 전 팔 접힘과 적재 상태를 관측한다. 이상 시 관제에서 `ros2 run repair_control cli estop on`을 요청하고 토픽·GUI·Isaac 화면에서 실제 정지를 확인한다. 실패 ID, arm_cmd/result, telemetry, DB와 로그를 보존한 뒤 자신이 시작한 프로세스만 정상 종료한다. timeout 이후 물체와 팔 자세를 확인하기 전에는 명령을 재시도하지 않는다.

## Fake 시험

별도 도메인과 DB에서 [테스트 문서](TESTING.md)의 Fake 절차를 사용한다. `tools/experiment/run_gpu_scenarios.py`는 가짜 Detect와 직결 주행을 쓰는 시험 하네스다. Nav2·실제 YOLO·물리 하역을 결합한 위 시험의 합격 근거로 사용하지 않는다.

## 작업대 물품 랜덤 재배치 (PR #137)

통합 Isaac과 관제는 별도 환경변수 설정 없이 재배치를 기본 활성화한다. 같은 ROS 도메인에서 실행하면 일반 정리와 공구상자 회수 요청 시 작업장별 재배치 서비스의 성공 응답 후 기존 정리 절차가 진행된다. 서비스 연결·응답 실패는 정리 실패로 처리한다. `fake` 및 `fake_slots` 관제 프로필과 Isaac standalone·retail 독립 경로는 제외한다.

비활성화하려면 Isaac과 관제 **각 터미널**에 `export REPAIR_WORKBENCH_SHUFFLE=0`을 설정한 후 실행한다. 멀티 PC에서도 기본 활성화에는 별도 설정이 필요 없다. 실행 검증: **NOT TESTED**.

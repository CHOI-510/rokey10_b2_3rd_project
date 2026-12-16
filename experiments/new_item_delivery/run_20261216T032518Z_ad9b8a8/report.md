# 신규 품목 연결 및 toolbox_A 사전 검증

- Run ID: `run_20261216T032518Z_ad9b8a8`
- 목적: inventory → scene → Detect → ArmTask → PickPlace 설정 연결을 점검하고 toolbox_A 통합 운반 전제를 확인한다.
- 조건: feature 브랜치 `feature/yolo-multimodel-items`, 기준 SHA `ad9b8a80c00acf71cba700482e6f027b03735c56`, ROS 2 Jazzy, GPU RTX 5080 Laptop.
- 변경 상태: dirty; 상세 경로는 `metadata.json` 참조.

## 결과

- `./test.sh`: 343 passed.
- Bringup·신규 품목·공구 USD·YOLO 모델 매핑 및 품목 계약 집중 테스트: 36 passed.
- Detect 서비스 요청·실패 처리·RGB-D/CameraInfo/TF 기하 변환 mock 테스트: 3 passed. Control DetectClient 요청/응답 회귀: 2 passed.
- toolbox_A wrist RGB CPU 실제 YOLO: class `toolbox_A`, confidence 0.970377, 18,412 mask px. toolbox_B wrist RGB CPU 실제 YOLO: class `toolbox_B`, confidence 0.976503, 18,516 mask px. 저장된 이전 standalone grasp run 이미지 사용; 신규 Isaac/실시간 영상 아님.
- Retail model CPU inference: 실제 다운로드된 콘크리트 블록 음성 대조 사진에서 세 클래스 모두 0 mask / confidence 0.0. 이것은 타깃 품목 양성 검증이 아니다.
- 품목 계약 검사: toolbox_A/B는 scene USD와 ArmTask ID 연결 확인. retail USD 파일 경로 존재. bulb_box는 전용 USD가 없어 `missing_item_usd`로 차단.
- 전체 colcon build: 11 packages finished.
- 실제 Isaac toolbox_A 파지 및 이동은 **NOT TESTED**. 시작 직전 GPU 사용량 866/16303 MiB, GPU 5%, Isaac PID 66023이 `/tmp/repair-step02-physical.2DNg19/entry.py`로 실행 중이었다. 프로세스/ROS domain을 건드리지 않았고 중복 Isaac을 띄우지 않았다.
- 기존 toolbox 몸통 top-down 실험 8/8 조건 PASS는 standalone CV 시험이며 ROS/ArmTask/Nav2 운반 통합 증거가 아니다.
- 저장소에서 RGB 손목 사진 외에 depth 이미지와 동기화된 CameraInfo/TF 기록 또는 rosbag을 찾지 못했다. RGB-D/TF의 실제 표본 변환은 **NOT TESTED**; 검증은 mock 기하 입력에 한정한다.

## 한계와 다음 단계

ArmTask는 Detect의 base_link 기준 자세를 직접 grasp pose로 사용하고, grasp USD는 실제 물리 물체를 판정한다. 이 연결의 실제 손목 RGB-D 검출, 파지, 베이스 트레이 적재, 관제 이동·작업대 배치·충전소 복귀는 GPU가 비고 독립 domain 138을 사용할 수 있을 때 toolbox_A 한 건부터 검증해야 한다. 그때까지 toolbox_B/retail 실행과 추가 접근 시퀀스는 통합 성공으로 표시하지 않는다.

## 재현

```bash
source /opt/ros/jazzy/setup.bash
source /tmp/yolo-items-install/setup.bash
./test.sh
ROS_HOME=/tmp/yolo-items-ros python3 -m pytest -q \
  repair_bringup/test/test_spawn_bringup.py \
  repair_bringup/test/test_item_links.py \
  repair_control/test/test_new_items.py \
  repair_common/test/test_toolbox_assets.py \
  repair_vision/test/test_model_catalog.py \
  repair_vision/test/test_detect_service.py
```

## GPU 소유자 확인 뒤 toolbox_A E2E 재개

아래 명령은 이번 Run에서 **실행하지 않았다**. GPU/Isaac 담당자가 사용을 마치고 domain 138이 비었음을 확인한 뒤, 같은 domain을 쓰는 통합 단말에서만 실행한다. PID 66023 및 domain 142 프로세스를 중단하거나 수정하지 않는다.

```bash
cd /home/rokey/verify_nav_ws/src/repair_project
source /opt/ros/jazzy/setup.bash
source /tmp/yolo-items-install/setup.bash
export ROS_DOMAIN_ID=138
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/fastdds_whitelist.xml"
export REPAIR_REPO="$PWD"
export ISAAC_DIR="$HOME/isaacsim"
export ISAAC_LOG_PATH=/tmp/isaac-toolbox-yolo-domain138.log
ros2 launch repair_bringup up.launch.py \
  layout:=two host:=gpu_a robots:=robot1 \
  use_fake:=false isaac:=true \
  isaac_args:="--headless --environment unified --robots robot1 --play-on-start --wrist-camera" \
  move_backend:=reservations cooperative_transport:=false \
  sensor_odom:=false lidar_icp:=false manip_task:=false \
  db_path:=/tmp/repair-toolbox-yolo-domain138.db \
  toolbox_weights:=/home/rokey/Downloads/toolbox_AB_seg_best.pt \
  retail_weights:=/home/rokey/Downloads/retail_3cls_seg_best.pt \
  device:=cuda:0 depth_fallback:=off
```

실행 후 순서: `/clock`, `/robot1/scan`, `/vision/detect`, `/robot1/pick_place` 확인 → 재고 1개 보충 → `/work/request`에 `toolbox_A` 1개 요청 → wrist Detect 성공과 base_link pose 확인 → 실제 그리퍼 파지 및 베이스 트레이 적재 → 주행 중 적재 유지 → `/work/done` → 지정 작업대에서 회수·반납 경로 및 충전소 복귀 확인. 각 단계의 서비스 응답, ROS 로그, 관측 화면과 물리 성공 기준을 새 Run에 기록한다.

```bash
ros2 service call /inventory/adjust repair_interfaces/srv/InventoryAdjust "{item: toolbox_A, delta: 1}"
ros2 service call /work/request repair_interfaces/srv/WorkRequest \
  "{items: [{item: toolbox_A, count: 1}], workplace: '', robot_ids: [robot1]}"
# 수락 응답의 task_id를 넣어 작업 완료를 통지한다.
ros2 service call /work/done repair_interfaces/srv/WorkDone "{task_id: '<TASK_ID>'}"
```

현재 남은 통합 결함/조건: 실시간 RGB-D/TF 검증, Detect→ArmTask 실제 grasp pose 경로, 파지·트레이 적재 중 물리 충돌/운반 유지, 관제 완료 이후 복귀 경로는 아직 실증되지 않았다. bulb_box에는 전용 USD가 없어 계속 차단한다. retail 양성 사진 및 깊이 센서는 미확보 상태다.

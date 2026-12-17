# PR #112 교육장 공정 인수

기준 `4a136dfe`. 이번 변경의 확인 범위는 Python 구문, launch와 action 호출 경로, USD 속성·해시 비교 및 Git diff다. Isaac, GPU, 모델 추론, 공급·회수 시나리오는 NOT TESTED.

| 상태 | 항목 |
|---|---|
| 구현 반영 | #111 `5a3c7d5`의 정리대 높이 0.45 m와 상자 배치. 기존 축소 장면을 기준으로 테이블 Z scale과 네 상자 변환만 이관해 기존 X scale 0.7과 지도 파일을 보존 |
| 구현 반영 | Pocket의 선택적 관제 공급. 예약 Nav2 → 정면 RGB-D·Detect → 예약을 유지한 메카넘 근접 → 기존 상부 깊이·파지·Pocket 적재 → 수납 → Nav2 작업대 이동 → 기존 홈 재파지·배치·수납 |
| 구현 반영 | 단독 `toolbox_approach` 계획도 운영과 같은 근접·상부 인식·파지·적재 실행기를 사용. 독립 계획은 등록된 스캔 위치에서 시작 |
| 부분 완료 | 기존 공구상자 회수 FSM과 `workbench_retrieve` 단독 경로 보존. #111 사선 스캔, 다중 적재, 홈 걸림 복구, 책상 반환 시퀀스는 #111 원본 단독 시험에 남음 |
| 부분 완료 | 기존 범퍼 협동 브리지·관제는 `--cooperative-transport`로 선택. 기존 동작 및 모델 조건은 coop 설정을 따름 |
| 미구현 유지 | 운영 흡착 PickPlace. 기존 SurfaceGripper와 재고 박스 독립 시험을 사용 |
| 실동작 미검증 | 공급 전체, 3대 동시 직접 접근 시 주변 교통, 취소 이후 바퀴 정지, 레이저 보호 범위, 회수, 흡착 운반 완주, 범퍼 및 교육장 모델 |

직접 접근은 기본 꺼짐이다. PickPlace가 MoveTo Drive Gate의 소유권을 얻은 뒤 명령을 보내고, Isaac은 wheel actuation 실행 연결만 일시 분리한다. 상부 관측은 기존 메카넘 접근이 종료된 뒤 진행한다. 직접 접근 중에는 스캔 최신성과 접근 방향의 차체 풋프린트를 확인한다. 성공·취소·실패에서는 생성기의 정리 구간에서 바퀴 속도를 0으로 쓰고 연결을 복원한다. ROS 응답 또는 수납 상태가 불확실하면 Drive Gate를 해제하지 않는다. 재시작 전 대상 로봇, 팔, 바퀴, 보유 물체를 확인한다. 기본 주행과 센서 융합 경로를 그대로 사용한다.

집 PC에서 확인한 `/data/LDownloads/best.pt`는 segmentation이지만 정비 부품·범퍼 분류 모델이다. 요청된 A/B 및 retail 모델에는 해당하지 않는다. 추가 탐색과 추론은 수행하지 않았다.

## 교육장 PC 준비

```bash
git fetch origin refactor/system-v2
git switch refactor/system-v2
git pull --ff-only origin refactor/system-v2

export ISAAC_DIR=/absolute/path/to/isaacsim
export REPAIR_VISION_PYTHON=/absolute/path/to/jazzy-vision-venv/bin/python
export REPAIR_TOOLBOX_VISION_PYTHON="$REPAIR_VISION_PYTHON"
export REPAIR_TOOLBOX_WEIGHTS=/absolute/path/to/toolbox_AB_seg_best.pt
export REPAIR_RETAIL_WEIGHTS=/absolute/path/to/retail_3cls_seg_best.pt
export ROS_DOMAIN_ID=218 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
./run.sh build --executor sequential

source /opt/ros/jazzy/setup.bash
source .v2-build/install/local_setup.bash
"$REPAIR_VISION_PYTHON" -c 'import rclpy, ultralytics; print(ultralytics.__version__)'
```

Jazzy overlay를 읽을 수 있는 Python 3.12 비전 환경을 사용한다. 교육장에서는 `YOLO(path).task`가 두 파일 모두 `segment`인지 확인한다. 이름은 A/B가 `toolbox_A`, `toolbox_B`, retail이 `bulb_box`, `engine_oil`, `washer_fluid`여야 한다. ROS Detect launch에는 `REPAIR_VISION_PYTHON`을, #106 독립 실행에는 `REPAIR_TOOLBOX_VISION_PYTHON`을 사용한다.

## 단계별 실행

### 공통 Skill로 정면 인식부터 Pocket까지

실제 RGB-D를 얻으려면 모델을 설정하고 다음을 단독 실행한다. 이 계획은 `toolbox_scan`에 스폰하며 작업대까지 이동하는 Nav2는 통합 시험에서 사용한다.

```bash
cat >/tmp/toolbox-A-live.yaml <<'PLAN'
start_at: toolbox_scan
stages:
  - {skill: stow}
  - {skill: front_recognize, item: toolbox_A}
  - {skill: toolbox_approach, item: toolbox_A}
PLAN
timeout -s INT -k 20s 8m ./run.sh standalone --live --headless \
  --plan /tmp/toolbox-A-live.yaml --tray-profile pocket --domain 219
```

별도 RGB-D 캡처 또는 #106 독립 실행은 아래 명령을 사용한다.

```bash
export ISAAC="$ISAAC_DIR"
isaacpjt/repair_shop/toolbox_grasp/run.sh --out /tmp/toolbox-A-front \
  --item toolbox_A --current-scene --waypoint-scan --capture-front
isaacpjt/repair_shop/toolbox_grasp/run.sh --out /tmp/toolbox-A-original \
  --item toolbox_A --current-scene --waypoint-scan --attempt-pick
```

Replay는 측정된 `pose_base: [x, y, z, yaw]`가 있는 계획을 `--live` 없이 실행한다. `toolbox_approach`의 위치와 자세는 정리대의 실제 물체 및 등록 스캔 위치와 일치해야 한다. Replay의 물리 결과는 AI 추론 검증으로 기록하지 않는다.

### robot1의 전체 공급

별도 터미널에서도 같은 ROS 도메인과 overlay를 사용한다. 먼저 단일 로봇으로 확인한다.

```bash
timeout -s INT -k 20s 12m ./run.sh system --robots 1 --domain 218 \
  --headless --tray-profile pocket --toolbox-supply-only --toolbox-direct-approach
```

```bash
ROS_DOMAIN_ID=218 ./run.sh check --runtime --robots robot1 --timeout 12
ROS_DOMAIN_ID=218 ./run.sh scenario toolbox_supply --item toolbox_A
```

같은 명령의 `--robots 3`이 3대 구성이다. 기존 예약 Nav2 접근을 비교하려면 `--toolbox-direct-approach`를 생략한다.

### 독립 흡착과 범퍼

```bash
ISAAC="$ISAAC_DIR" OUT=/tmp/pr112-suction-L \
  bash isaacpjt/repair_shop/suction/run.sh --headless --no-render \
  --box StockBox_1_1_1_L
```

범퍼는 기존 협동 모델·마커 환경과 `COBOT3_SEG13_PYTHON`을 준비한 다음 별도 세션에서 `./run.sh system --robots 3 --domain 218 --tray-profile pocket --cooperative-transport`로 기동한다. 기존 관리자·작업자 요청 화면에서 범퍼 공급을 선택한다.

### #111 회수 원본

#111의 다중 회수는 원본 checkout에서 별도 실험한다. 장거리 운송은 원본의 시험용 순간이동 경로다. 이 실행은 V2 통합 회수의 합격 근거에 포함하지 않는다.

```bash
git fetch origin pull/111/head
git worktree add --detach /tmp/repair-pr111-return 97f50e5d6f77e95f883b080f6406ace237e6e74c
cd /tmp/repair-pr111-return
ISAAC="$ISAAC_DIR" isaacpjt/repair_shop/toolbox_grasp/run.sh \
  --out /tmp/pr111-return-A --return-to-shelf --items toolbox_A \
  --vision-python "$REPAIR_TOOLBOX_VISION_PYTHON" \
  --vision-weights "$REPAIR_TOOLBOX_WEIGHTS" --retail-weights "$REPAIR_RETAIL_WEIGHTS"
```

## 증거

초기 환경 검사 `run_20261216T105049764049Z_jeong_env-sync_27c58396`은 layout 도구의 축약 설정에서 rack fallback 참조 오류로 종료 1이었다. 상판 높이를 조립 USD에서 얻도록 수정했다. 후속 지시에 따라 전체 layout·단위 시험과 GPU 시험은 재실행하지 않았다. 이전 PR의 GPU PASS 결과와 이번 변경의 미검증 상태는 각각 기록한다.

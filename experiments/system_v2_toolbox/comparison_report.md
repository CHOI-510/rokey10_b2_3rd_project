# System V2 공구상자 및 카메라 검증

IsaacSim16의 RTX 5080 Laptop GPU, Isaac Sim 5.1, ROS Jazzy, 도메인 141에서 robot1과 Pocket 트레이를 사용했다. 시뮬레이터의 동역학을 사용했다. 조작 추론은 첫 실행에서 CPU 전용 가상환경을 잘못 선택해 실패했고, 후속 실행은 기존 시스템 Python Torch 2.15.0+cu132와 Ultralytics 8.4.239를 사용했다.

| 실행 | 상태 | 관측 |
| --- | --- | --- |
| run_20261217T011631Z_IsaacSim16_toolbox_baseline | FAIL (공급), PASS (주행·카메라) | Nav2 도착 후 같은 stamp의 손목 RGB-D·CameraInfo·동적 TF를 수신했다. CPU 전용 Torch가 cuda:0 요청을 거절해 파지 요청 전 종료했다. 스냅샷을 동일 v2 체크포인트로 CPU 재추론했다. |
| run_20261217T011858319147Z_IsaacSim16_system_v2_toolbox_f5e3f6a3 | PASS (Pocket 적재), FAIL (배치) | 장식 상자 비활성화 시안에서 GPU 검출 conf 0.895, 직접 접근 오차 0.040 m / 0.010 rad, 물리 파지 상승 0.101 m, Pocket 적재와 팔 복귀를 확인했다. 배치 비교에서 5 cm 격자 42칸이 기존 지도에만 막혔다. |
| run_20261217T012207467710Z_IsaacSim16_system_v2_toolbox_ab7ceb4a | PASS (Pocket·카메라), FAIL (후속 운반) | 최종 코드 5146ec7에서 conf 0.897, 접근 오차 0.040 m / 0.003 rad, 물리 파지 상승 0.101 m, Pocket 적재 및 팔 복귀 응답 ok. 적재 직후 (5.19, -7.28) m에서 작업대로 출발하려 했으나 Collision Monitor Stop 후 Nav2가 반복해서 진행 실패를 보고했다. 확인 후 검증 세션을 종료했다. |
| layout-base / layout-deactivate / layout-final | PASS / FAIL / PASS | 동일 check_shop.py에서 베이스 0칸, 비활성화 시안 42칸, 렌더링만 제외한 최종안 0칸 차이(shop.pgm). |
| focused / baseline-tests | PASS / FAIL | 관련 단위 테스트 28개 통과. ./test.sh 269개 통과, 1개 건너뜀, 4개 실패. 실패는 운영 품목, standalone 그립 프리셋, suction 테스트 double, 일반 요청의 driver 항목 검사다. |
| syntax / diff | PASS | 수정 Python 파일 컴파일, 셸 구문 검사, git diff --check 통과. |

## 원인과 계측

최초 실행의 손목 RGB·Depth·CameraInfo와 동적 TF는 샘플 1개에서 시뮬레이션 stamp 51.808336035 s로 일치했다. 이미지 프레임은 d455_camera_optical_frame, TF 부모는 base_link였다. USD 색상 카메라를 ROS optical 관례로 변환한 방향은 기존 optical Prim과 일치했다. 두 원점 거리는 약 11.5 mm였다. K는 fx=fy=317.043 px, cx=320.0 px, cy=201.5 px였고, 정상 공구상자의 중앙 depth는 A 약 2.972 m, B 약 3.011 m였다.

| 클래스 | v2 순위 | confidence | 깊이 재투영 월드 XY (m) | 일치하는 상자 |
| --- | --- | --- | --- | --- |
| toolbox_A | 1 | 0.938 | (4.258, -8.022) | 장식 A1, USD bbox 중심 (4.233, -8.081) |
| toolbox_A | 2 | 0.926 | (5.193, -8.022) | 집기 슬롯 (5.183, -8.080) |
| toolbox_B | 1 | 0.922 | (7.120, -8.022) | 장식 B2, USD bbox 중심 (7.133, -8.080) |
| toolbox_B | 2 | 0.919 | (6.185, -8.022) | 집기 슬롯 (6.183, -8.080) |

표는 같은 GPU 렌더링 스냅샷을 CPU에서 재추론하여 마스크의 image-plane depth를 월드 좌표로 투영한 결과다. 정면 보정 55 mm 적용 전 수치다. A1은 A 슬롯에서 약 0.93 m, B2는 B 슬롯에서 약 0.94 m 떨어져 있었다. 위치 오차가 0.40 m를 넘으면 CV base 및 world, 예상 XY, 실제 Prim 위치, bbox 중심과 명령 시 베이스 자세를 기록하도록 했다. 첫 촬영 시 베이스 XYZ는 (5.729, -4.762, 0.023) m였다. 캡처와 명령 순간 사이 베이스 위치 차이는 N/A, 독립 교정판 검사는 NOT TESTED다.

robot1 전방 RGB·Depth·CameraInfo는 동일 프레임 및 stamp 135.241673720 s (최종 실행)를 보냈고 늦게 참가한 robot1 tf_static 구독자에서 base_link → nav_camera_optical_frame을 수신했다. CCTV 네 대의 공용 이미지 토픽을 확인했다. Detect의 TF 버퍼는 각 로봇의 tf와 tf_static만 구독한다. robot2–4 동시 발행, 전방 YOLO 감속, toolbox_B 물리 파지, batch CLEANUP, 실물 로봇은 NOT TESTED다. 최종 재실행에서는 별도 손목 재수집 도구가 정확한 TF 쌍을 보존하지 못해 100초 후 종료했으며, Detect 서버의 GPU 검출은 성공했다.

## 재현 및 증거

~~~bash
export ISAAC_DIR=/home/rokey/isaacsim ROS_DOMAIN_ID=141
export REPAIR_VISION_PYTHON=/usr/bin/python3
export REPAIR_TOOLBOX_WEIGHTS="$HOME/Downloads/toolbox_AB_seg_v2_best.pt"
export REPAIR_RETAIL_WEIGHTS="$HOME/Downloads/retail_3cls_seg_v2_best.pt"
./run.sh build --packages-select repair_bringup
./run.sh system --layout solo --host gpu_a --robots 1 --domain 141 --headless --no-gui --no-web --no-worker-walk --nav-camera-depth --toolbox-direct-approach --toolbox-supply-only --toolbox-batch-cleanup --apply-demo-inventory --db-path "$PWD/fix-112-test.db"
~~~

별도 터미널에서 ROS_DOMAIN_ID=141 ./run.sh scenario toolbox_supply --item toolbox_A를 실행한다. 전방 YOLO를 함께 시험할 때는 --forward-vision --vision-slowdown --nav-vision-weights "$HOME/Downloads/nav_yolo11n.pt"를 실행에 추가한다.

원본 증거는 IsaacSim16의 레포 내부 .v2-build/log/fix-112/에 있다. 현장 접근 권한이 있는 사용자만 해당 경로를 열 수 있다. 최초 실행 system.log·isaac.log, capture.log, predictions.log, scan.png, depth.npy, post/와 final/의 메타데이터 및 원본 로그, layout-*.log, focused.log, baseline-tests.log를 보관했다. 로컬 worker 설정과 TF 그래프 파일은 커밋에서 제외했다.

관련 검사는 기존 Jazzy 및 .v2-build/install 환경을 활성화한 뒤 아래와 같이 실행했다.

~~~bash
source /opt/ros/jazzy/setup.bash
source .v2-build/install/local_setup.bash
export REPAIR_CONFIG_DIR="$PWD/repair_common/config"
python3 -m pytest -q repair_bringup/test/test_spawn_bringup.py operations/repair_control/test/test_toolbox_delivery_contract.py isaacpjt/repair_shop/toolbox_grasp/test_scan_geometry.py
PYTHONPATH="$HOME/.venvs/usd/lib/python3.12/site-packages" python3 tools/layout/check_shop.py
~~~

모델 SHA-256은 toolbox_AB_seg_v2_best.pt bf9998e6c3372f0718da0ebaad2f42c4ed2d2fde162524b5919d0e597271146c, retail_3cls_seg_v2_best.pt 2740fca4368619ff9df7c4cc797ef374cfa8b7f94d08b5a39a3c86d2f5d804b5, nav_yolo11n.pt 5e6a5da93ca59e94880834edeb41cd0a8c0e10df3cfc520df0ce4b0a75b2e648이다. 주행과 판매 모델 파일은 보존했으며 이번 실행에서 사용하지 않았다.

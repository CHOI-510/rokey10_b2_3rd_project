# Pocket 적재 후 출발 검증

## 회귀 실패 비교

IsaacSim16에서 범위를 네 테스트로 고정하고 별도 worktree의 refactor/system-v2 8dc5a9e와 PR #124의 시작 HEAD 45bca06을 각각 실행했다. 양쪽 모두 동일한 네 테스트가 동일한 조건에서 실패했다. 두 실행의 종료 코드는 각각 1이다. 신규 패키지 설치나 테스트 수정 없이 비교했다.

| 테스트 | 원인과 영향 |
| --- | --- |
| test_operating_items_are_consistent | driver가 품목 설정에는 있으나 시연 재고에서 누락됐다. 해당 레거시 품목의 운영 설정 검사 실패다. |
| test_standalone_grasp_requires_explicit_recorded_pose | standalone 기본 받침대를 column으로 기대하지만 설정은 tray를 사용한다. 프리셋 기본값 검사 실패다. |
| test_suction_pick_place_dispatch_uses_calibrated_executor | SimpleNamespace 테스트 객체에 local_only 속성이 없다. suction 실행기 단위 테스트가 예외로 중단됐다. |
| test_work_request_routes_bumper_to_shared_path_and_keeps_normal_requests | 일반 driver 요청이 품목 비허용으로 거부된다. 범퍼와 일반 요청 전환 계약 테스트의 driver 분기가 실패한다. |

원본 출력과 실행 명령은 IsaacSim16의 레포 내 .v2-build/log/fix-124/regressions-{base,head}.log 및 regressions.sh에 있다.

## Stop 원인

- 원래 #124 Run ab7ceb4a에서는 Pocket 적재 및 팔 복귀에 대한 PickPlace 성공 응답 직후 Nav2가 (5.19, -7.28) m에서 작업대 쪽으로 새 목표를 실행했다. Collision Monitor가 Stop을 발행했고 controller_server가 전진 실패를 반복했다.
- 진단 Run run_20261217T012921301496Z_IsaacSim16_toolbox_departure_1ae99074에서 PhysX 360개 광선의 가장 가까운 충돌체와 위치를 기록했다. 102.775 sim s 표본에서 Stop 내부 포인트 17개가 모두 /World/items/toolbox_A/Shell이었다. x 범위는 −0.2966~−0.0271 m, y 범위는 −0.2278~−0.1344 m, lidar 월드 높이는 약 0.593 m였다. 작업대, 주변 장애물, 팔은 이 표본의 Stop 내부에서 검출되지 않았다. 이 진단 시도는 별도의 Pocket slot_down 재탐색에서 중단했으므로 진단 Run 자체의 적재 후 Nav2 출발은 NOT TESTED다.
- Pocket의 baked USD 콜라이더 정점 664개를 chassis 기준으로 변환한 범위는 x ±0.4613 m, y ±0.3916 m, z 0.2800~0.5270 m다. Common footprint x ±0.52 m, y ±0.42 m 안에 있다. Stop 폴리곤 x −0.56~0.66 m, y ±0.50 m를 유지한다.
- 한 광선에서 안착 확인된 자기 로봇의 Pocket 적재물이 기존 footprint 안에 완전히 들어간 경우에만 기존 자체 반사와 동일하게 처리한다. 물체가 움직여 기존 안착 판정을 벗어나거나 footprint 밖으로 나오는 경우 측정에 포함된다. 같은 광선은 계속 검사해 다음 외부 표면을 사용하므로 다른 로봇과 공구상자, 작업대의 충돌점은 유효하다. 배치 회수는 기존의 확인된 슬롯별 적재 상태를 사용한다.

정적 검사 및 관련 모의 테스트 54개가 통과했다. 새 모의 테스트는 확인된 한 상자와 배치 슬롯, stow 해제, 안착 실패, footprint 이탈, 다른 상자, 같은 광선 뒤의 장애물을 검증한다.

~~~bash
source /opt/ros/jazzy/setup.bash
source .v2-build/install/local_setup.bash
PYTHONPATH="$PWD/isaacpjt/repair_shop:$PYTHONPATH" python3 -m pytest -q \
  isaacpjt/repair_shop/test/test_physics_lidar_payload.py \
  isaacpjt/repair_shop/test/test_physics_lidar_noise.py \
  isaacpjt/repair_shop/toolbox_grasp/test_scan_geometry.py \
  robotics/repair_navigation/test/test_drive_gate.py
~~~

## 재현

GPU A의 기존 ROS 오버레이와 Python 환경을 사용한다. 이번 변경은 Isaac Python 파일이므로 ROS 패키지 재빌드는 필요 없다.

~~~bash
export ROS_DOMAIN_ID=141 ISAAC_DIR=/home/rokey/isaacsim REPAIR_VISION_PYTHON=/usr/bin/python3
export REPAIR_TOOLBOX_WEIGHTS="$HOME/Downloads/toolbox_AB_seg_v2_best.pt"
export REPAIR_RETAIL_WEIGHTS="$HOME/Downloads/retail_3cls_seg_v2_best.pt"
./run.sh system --layout solo --host gpu_a --robots 1 --domain 141 --headless \
  --no-gui --no-web --no-worker-walk --no-cctv --nav-camera-depth \
  --toolbox-direct-approach --toolbox-supply-only --toolbox-batch-cleanup \
  --apply-demo-inventory --db-path "$PWD/fix-124-$(date +%s).db"
~~~

별도 터미널에서 Jazzy와 기존 V2 오버레이를 source하고 도메인 141로 실행한다. 각 공급의 인계 완료를 확인한 후 다음 명령으로 진행한다.

~~~bash
source /opt/ros/jazzy/setup.bash
source .v2-build/install/local_setup.bash
export ROS_DOMAIN_ID=141
ros2 run repair_control cli ops REQUEST --workplace lift_1 --items toolbox_A
ros2 run repair_control cli ops REQUEST --workplace lift_1 --items toolbox_B
ros2 run repair_control cli ops CLEANUP --workplace lift_1 --items toolbox_A,toolbox_B
~~~

원본 PhysX 로그, 상태 및 속도 시계열, 검증 DB와 실행 스냅샷은 IsaacSim16의 레포 내부 .v2-build/log/fix-124/{diagnose,final,light}/에 있다. 진단 시안의 임시 광선 계측 파일은 diagnose/physics_lidar_probe.py에 보관했다. 이 위치는 호스트 내부에서만 접근할 수 있다.

## 삽입 목표 보정

상자 인양은 성공했지만 기존 슬롯 하강이 연속해서 타임아웃됐다. f70c5fe5에서는 인양 후 기울기 3.8°, 슬롯 상부 기울기 6.4°였고, CCTV와 시뮬레이션 텔레메트리를 끈 29fe0045에서는 각각 2.0°와 3.9°였다. 성공했던 이전 #124 실행의 슬롯 상부 기울기는 0.3°였다. 기존 슬롯 목표가 명목상 패드 중심만 사용해 물리 파지 뒤 상자와 TCP 사이의 상대 자세 차이를 반영하지 않는 것을 확인했다. 기존 슬롯 상부와 하강 목표는 물리 인양 뒤 측정한 상자-to-TCP 변환으로 계산한다. 최종 안착 검증과 기존 하강 간극, 물리 접촉·인양 조건을 사용한다.

## 최종 실제 검증

run_20261217T013856499972Z_IsaacSim16_toolbox_departure_90fc26a2에서 최종 코드로 robot1을 단일 세션에서 검증했다. 노드 시작 직후 첫 요청은 로봇 배정 준비 전에 거절됐다. 준비 후 같은 세션의 T001에서 A 검출, 물리 파지와 Pocket 삽입 및 팔 복귀가 성공했다. 실행 중 추가 재시작은 없었다.

| 단계 | 결과 | 실측 |
| --- | --- | --- |
| A 관측점 주행, v2 검출 및 접근 | PASS | Nav2 목표 도달, conf 0.876, 접근 오차 0.040 m / −0.001 rad |
| A 파지 및 Pocket 안착 | PASS | 인양 0.102 m, 슬롯 상부·하강·릴리스 후 기울기 각각 0.1°, PickPlace bd0f-1 ok |
| Pocket 출발 후 작업대 운반 | FAIL | Nav2가 (5.19, −7.27) m에서 출발한 뒤 약 1.87 wall s에서 Stop. 정지 중 AMCL (5.251, −7.153) m. Nav2 진행 실패 4회 후 T001 취소 및 세션 종료 |
| A 작업대 재파지 및 배치, B 공급, A/B batch CLEANUP, robot1·robot2 동시 실행 | NOT TESTED | A 운반 단계 이후 요청을 진행하지 않았다. |

최종 정지 중 165.641675305 sim s의 실제 LaserScan에서 Stop 내부 17개가 로봇 뒤쪽 x −0.334~−0.064 m 및 y −0.251~−0.147 m에 남았다. 초기 PhysX 진단에서 확인한 자기 상자의 위치 및 형태와 일치한다. 최종 캡처에는 콜라이더 ID와 자체 반사 제외를 해제한 판정 조건이 없어, 출발 뒤 적재 상태의 어떤 판정이 반환을 재허용했는지는 확정하지 못했다. 별도 샘플에서 Nav2와 smoother는 비영(非零) 속도를 발행했고 Collision Monitor 출력 및 Drive Gate 최종 출력에서는 각 6초 동안 표본을 수신하지 못했다. 안전 정지 경로는 그대로 유지했다. 최종 원본은 seat/ 폴더에 보관했다.

# 로드맵 · 현재 상태와 남은 일

> 기준: main `17dd8f8` (#105 병합). [아키텍처](ARCHITECTURE.md) · [RMF 실행](../repair_openrmf/RMF_RUNBOOK.md) · [PR #51 통합 상태](PR51_BASELINE.md) · [실행 매뉴얼](PR51_RUNBOOK.md)

## 지금까지

**구현 완료**는 코드가 이 브랜치에 들어와 있다는 뜻이다. **검증**은 저장소에 근거(시험 코드, `experiments/` 실행 기록, 보고서)가 있는 범위만 적는다.
검증 수준은 세 단계로 나눈다: **단위**(CPU 단위 · mock 시험) → **Fake**(ROS 노드를 띄우고 fake 주행 · 팔 · 비전 · 장비로 실행) → **Isaac**(Isaac Sim 물리 · 센서로 실행). 실제 로봇 하드웨어 검증은 없다.

| 기능 | 구현 완료 (PR) | 실제 검증 완료 (근거) | 미검증 · 막힌 곳 |
|---|---|---|---|
| Open-RMF 독립 패키지 · 기본 reservations + Nav2 | #105 | [PR 당시 기본 빌드 · Fake · 회귀](TESTING.md#pr-105-검증-기록) | 실제 RMF/Isaac 및 ON/OFF 정량 비교 |
| RMF L1 · L2: `move_backend:=rmf` 로 이동만 RMF 가 조율 | #55 · adapter pin `c388eb3` | 단위 · Fake 2대 1회(소환 · 동시 이동 · 취소, [기록](../experiments/issue_026_rmf_l1l2/run_20261215_cpu_fake2/report.md)) | Isaac 실주행 · TF 위치 경로 · 비상정지 흐름 · 경합 재계획. 허용 목적지는 graph 생성 결과와 profile에 따름 |
| RMF L3-A: 장비 구역 잠금 → RMF lane closure (`zone_lanes:=true`) | #60 · #70 (차량 경로 리프트별) | Fake 2대, 시나리오별 1회씩 PASS ([잠금 · 대기](../experiments/issue_026_rmf_l3a/run_20261215T035518Z_fake2/report.md) · [리프트별 경로](../experiments/issue_026_rmf_l3a/run_20261215T051615Z_route_fake2/report.md)) | Isaac · 실제 차량 이동 · RMF 재계획으로 구역을 돌아가는 동작 · `lane_ack` 실패 경로 · 반복 |
| RMF L3-B: Dispatcher 입찰 배정 (`allocator:=rmf_bid`) | #62 · #72 (`rmf_timeout_sec`) | Fake 2대 PASS: 입찰 완주 · 바쁜 로봇 제외 · 취소 10/10, 혼합 장비 조건 4/4 ([최신 기록](../experiments/issue_026_rmf_l3b/run_20261215T063535Z_fake2_a1f649d/report.md) · [혼합 장비](../experiments/issue_026_rmf_l3b/run_20261215T064446Z_hw_a1f649d/report.md)) | 4대 구성 · 흡착 품목 입찰 · 실제 입찰 timeout 폴백 · 관제 재시작 · Isaac |
| RMF L3-C: 협동 운반 ↔ RMF (`cooperative:=true`) | #61 | 단위 시험만 (커밋 기록 CPU 217 PASS) | Fake · Isaac 전부. 집결 좌표와 작업장별 `route_zones` 현장 검증 |
| 신규 품목 7종 (공구상자 A · B, 전구박스, 엔진오일통, 워셔액통, 재고박스 소 · 대) | 설정 #52 · #69, GUI · Web · DB 누락 수정 #75 | 단위 시험 추가(`test_new_items.py` · `test_config.py` · `test_db.py`) | GUI · 웹 화면 · Isaac. 공구상자 2종·소매 3종 모델 매핑은 #101, 재고박스 소·대 모델 미연결. Isaac 품목·파지 통합 미검증, 흡착 파지 미구현. 초기 재고 0 |
| 이기종 로봇 배정: robot1 · 2 투핑거(`gripper`), robot3 · 4 흡착(`suction`) | #63 · #69 | 단위 · `./test.sh` PASS ([기록](../experiments/capability_alloc/run_20261215T022549213126Z_IsaacSim16_capability_alloc_87e7c3d6/report.md)), L3-B 혼합 장비 Fake | Isaac 에서 흡착 로봇의 관제 작업 (`suction_grasp_not_implemented`) |
| 흡착 재고박스 운반 시험 스크립트 (관제 · ROS 미경유) | #67 | Isaac 개발 PC 1회씩: 박스 L(트레이 적재) 성공 · S(손에 든 채) 성공 · S(트레이 적재) 실패 ([README](../isaacpjt/repair_shop/suction/README.md)) | 반복 · 위치 변동 · 아래층 박스 · 관제 연결 |
| 페데스탈 트레이 · 공구상자 에셋 | #52 · #65 · #64 | Isaac 안착 · j1 회전 측정 ([기록](../experiments/hw_pedestal_tray/)) · 장면 USD 검사 ([기록](../experiments/shop_environment_layout/report.md)) | 좁힌 공구상자 USD 자체의 파지 재검증 · 실제 그리퍼 파지 |
| GUI · Web: 품목별 지정 로봇 목록을 `requires` = `hardware` 로 거름, Web 설정 없으면 요청 차단 | #75 | 단위 시험(설정 · 로봇 매칭) | 실제 GUI · 태블릿 화면 확인 기록 없음 |
| DB: 스키마 v10 및 선택 RMF 원장, 옛 `tool_set_a/b` → `toolbox_A/B` 재고 병합 | #55 · #75 | 단위(`test_db.py`) | 실제 운영 DB 파일 이관 기록 없음 |
| 센서 기반 주행 (`sensor_odom:=true`, wheel odometry + IMU EKF) | `125c3d9` (#66) | Isaac GUI robot1 왕복 1회: 두 목적지 최대 오차 9.45 cm · 0.19°, 첫 접근은 Scan Refinement 대응점 부족으로 중단 후 재정렬 ([기록](../experiments/robot1_sensor_gui_20261215/README.md)) | 반복 · 다로봇 · 협동 · smoke. 기본값은 꺼짐, 기본 바퀴 기구학 파일은 비어 있음 |
| MoveTo 모드 `TRANSIT` · `WAIT` · `FINAL` | `219092d` (#66) | 단위(`test_move_to_modes.py`) | 실주행 실행 기록이 저장소에 없음. 관제는 mode 를 비워 보내므로(=`FINAL`) 지금 작업 흐름은 기존 정차와 같다 |
| 협동 범퍼 운반 (`CooperativeTransport` 브리지 · Isaac 실행기) | #36 · #51 | Isaac 실행기 단독(관제 미경유): 정위치 · 변위 범퍼 운반 · 안착 PASS ([협동 README](../isaacpjt/repair_shop/coop/README.md) 「검증 상태」 · [기록](../experiments/pr36_coop/comparison_report.md)), Fake 관제 smoke T001 SUCCESS ([기록](../experiments/coop_transport/comparison_report.md)) | Isaac 에서 관제 → 브리지 → 실행기 전체 사이클 · 정지 · 격리 경로 |
| 리프트 1 · 2 (Isaac `LiftMotion`) | #22 | Isaac 단독 · 동시 · 반복 승강 · 정지 후 복구 9건 `ok` ([기록](../experiments/issue_022_lift_integration/comparison_report.md)) | 관제 시나리오 자동 연동(수동 조작만) |
| 차량 입출고 (Isaac `VehicleMotion`) | #38 | Isaac 부분: car_1 → lift_1 입고 · 차량 실은 승강 `ok`, car_1 출고 1회 `ok` ([기록](../experiments/vehicle_inout/)) | car_2 입고는 입구 바닥 경계에서 정지, 출고 timeout 실패 기록 있음, 반복 미확인 |
| PR #51 실행부 (unified 장면 · 손목 RGB-D + YOLO · 물리 파지 · 트레이) | #51 · #54 · #57 · #59 | Isaac robot1 드릴 한 사이클(마지막 rack 반납 timeout → `T001 FAILED`, [기록](../experiments/pr51_integration/run_20261215_teamlead_robot1/report.md)), 2대 팔 응답 구간 PASS · 전체 작업 FAIL ([기록](../experiments/pr51_integration/run_20261215_dual_arm_reply/report.md)) | 2대 전체 사이클 완주 |
| 지게차 | #64 에서 제거 | — | 최종 구성에서 제외 |
| 최종 운영 시나리오 관제 A · B · C (설정 · ManipTask 번역 · 세션 · 제어권 · 공급 · 정리 · 대기열 · 범퍼 협동 · ASSIST · 자동 대피) | #86 · #87 · #88 | 단위 (`test_ops*.py` · PR #86 ~ #88 본문 보고) · fake 프로필 | 실행부 ManipTask 스킬 연결 (`capabilities.yaml` real 프로필은 `rack_pick` · `stock_pick` · 협동만 켜짐) · Isaac |
| 관리자 GUI 카메라 3대 · 지도 · 로그 검색 · DB 통계 화면, 작업자 웹 정리 | #89 | 단위 · 오프스크린 렌더 ([기록](../experiments/gui_web_polish/)) | 실제 GUI · 태블릿 장시간 사용 |
| P0 안전: ManipTask 시간 초과 stop · `stopped` 기준 arm_safe · 범퍼 `supply_from` · 보닛 점유 · 격리 해제(RELEASE) | #90 | 단위 ([기록](../experiments/control_p0_safety/)) | Isaac 에서 정지 확인 실패 경로 |
| RMF 일방통행 lane · 왕복 도달 검사 · 구역 lane 번호 | #91 | 단위 ([기록](../experiments/rmf_oneway_lanes/)) | adapter 실경로 계획 |
| #85 새 지도 기준 장소 27곳 · 가운데 2차선 도로망 · 차량 큰 길 / 회전 구역 · 공용 범퍼 거치대 + #73 · #74 · #85 통합 | #92 | 단위 · `shop_collision` 외접원 0.688 m · 충전소 왕복 검사 ([기록](../experiments/map85_layout/)) | 새 좌표 실주행 정차 (`provisional` 좌표) · 협동 실행기의 공용 거치대 · 공구정리대 2 장면 배치 |
| 공구상자 몸통 수직 파지 → 트레이 홈 (CV) | #73 | 교육장 GPU 검증 ([기록](../experiments/toolbox_body_grasp/)) | 관제 경유 사이클 |
| 협동 범퍼: AI 범퍼 포착 → 마커 인식 파지 → 운반 | #74 | Isaac 실행기 (PR 보고) | 관제 → 브리지 → 실행기 전체 사이클 |
| 최신 정비소 지도 · LiDAR 주행 안정화 · LiDAR ICP + EKF | #85 | Isaac robot1 ([기록](../experiments/robot1_lidar_map/)) | 다로봇 · 반복 · 새 장면 정차 |
| 멀티 PC 실행 `up.launch.py` · `deploy.yaml` 배치 · Isaac 준비 게이트 | #93 | 단위 (`test_deploy.py`) · 구문 ([기록](../experiments/bringup_up/)) | **실제 `ros2 launch` 실행** · Isaac 동시 기동 · PC 분할 |

## 남은 일

0. **멀티 PC 기동 확인**: `up.launch.py` `solo` fake → `two` (GPU A + 관제) → `three` (비전 분리)
1. **새 지도 정차 확인**: `status: provisional` 좌표 실측 · 공용 범퍼 거치대 · 공구정리대 2 장면 배치
2. **2대 전체 사이클**: Isaac + Nav2 에서 robot1 · 2 요청 → 하역 → 회수 → 복귀, 협동 범퍼 포함
3. **RMF 실주행**: L1 · L2 와 L3-A · B · C 를 Isaac 에서 확인. 2대 교차 · 대기 자리 간격 · 정지 확인 ([RMF 실행](../repair_openrmf/RMF_RUNBOOK.md) 「알아둘 동작」)
4. **신규 품목 · ManipTask 스킬 실행부 연결**: 남은 품목의 비전 매핑, Isaac 품목 · 파지 설정, 흡착 파지를 관제 경로에 연결, 시연 재고 입력
5. **흡착 로봇 관제 작업**: 지금은 Isaac 에서 `suction_grasp_not_implemented` 로 응답
6. **장비 자동 시나리오**: 리프트 · 차량은 아직 수동 조작만

판단 기준: ● 지금 구조로 바로 됨 · ◐ 하루 ~ 이틀 집중하면 됨 · ○ 시연 전엔 위험 (데모 영상 · 발표 '확장' 으로) · ✕ 이번 과정에선 무리.

---

## 비전 · 셋으로 나눔

`/vision/detect` 는 지금 팔 비전 하나. 세 비전은 **입력 · 출력 · 소비자가 달라서 노드를 나눈다** (관제를 거친다는 규칙은 그대로).

| | 팔 비전 (객체 인식) | 주행 비전 (회피 · 정밀 주차) | 관제 비전 (전체 감시) |
|---|---|---|---|
| 담당 (제안) | 지환 | 우현 | 은정 |
| 입력 | 손목 D455 `/robotN/wrist_cam/*` | 로봇 전방 카메라 · 라이다 · (정밀 주차) 바닥 · 트레이 마커 | 천장 CCTV `/cctv/*/image` (Isaac 카메라) |
| 출력 | `/vision/detect` → `robotN/base_link` 좌표 | Nav2 costmap 장애물 · 정차 보정값 (move_to_server 안에서) | `/control/vision_events` (사람 진입 · 미끄러진 물체 · 로봇 정지 감지) → 관제 알림 |
| 모델 | 현재 팀 공유 13종 Segmentation 가중치 · 관제 driver는 drill | 1차: 라이다만 · 확장: depth 장애물 · ArUco/AprilTag 정차 | YOLO 사람 · 물체 + 구역 규칙 |
| 지금 상태 | RGB-D · YOLO · 3D pose 구현, robot1 드릴 확인 | 라이다 Nav2 · TF 정차 보정 있음 | 없음 |
| 현실 판단 | ◐ 1 ~ 2차 | 정밀 주차 ◐ · 카메라 회피 ○ | 화면 표시 ◐ · 이벤트 ○ |

- 시뮬에서는 Isaac 이 물체 정답 위치 · 세그멘테이션 마스크를 줄 수 있어 **학습 데이터를 자동으로 만든다** (Replicator). 손으로 라벨링하지 말 것.
- 주행 비전의 정밀 주차는 트레이 앞 마커 + 마지막 30 cm 보정이면 충분. 지금의 `move_to_server` 정차 보정 자리에 끼운다.
- 관제 비전은 1단계로 **CCTV 영상을 GUI · 웹에 띄우는 것만**도 시연 효과가 크다 (`web_video_server`).

## 팔 · MoveIt · 강화학습 · 협동

### MoveIt — 최종 목표 (◐)

[mobile_manipulator_set](https://github.com/CHOI-510/mobile_manipulator_set) 에 **같은 로봇(Ridgeback + UR10e + 2F-140 + D455)** 의 URDF · MoveIt 설정(`arm` 그룹 · KDL · OMPL RRTConnect)이 Gazebo 로 검증돼 있다. 관절 이름(`ur_*` · 그리퍼)도 Isaac 장면과 같다 → **재사용 가능**.

Isaac 에 붙이는 방법:

```
MoveIt move_group (mobile_manipulator_set 의 URDF · SRDF)
   └ ros2_control + topic_based_ros2_control  ──/robot1/joint_command──▶ Isaac (ArticulationController)
                                              ◀──/robot1/joint_states──
repair pick_place_server: PickPlace 액션 → MoveIt (접근 · 파지 · 상승 · 놓기)  ← 지금 arm_cmd 자리만 교체
```

- 관제 · 액션 인터페이스는 안 바뀐다 (`pick_place_server.py` 의 `_send()` 자리만 교체 · 처음부터 그렇게 설계함).
- Isaac 쪽: 장면 ROS2 그래프에 `joint_states` 발행 · `joint_command` 구독 노드 추가 (robot1 만 먼저).
- 순서: ① robot1 MoveIt 로 빈 공간 자세 이동 ② 파지 1회 ③ 4대 namespace (move_group 4개는 무거움 → 2대만).
- 판단: **어려운 건 첫 한 대**(Isaac ↔ ros2_control 연결 · 파지 튜닝)이고, 한 대가 되면 나머지는 같은 설정을 namespace 만 바꿔 띄우는 launch 작업이다.
  4대로 늘릴 때의 실제 제약은 코드가 아니라 **PC A 부하** (Isaac + Nav2 4세트 + move_group 4개). 출동하는 2대만 MoveIt, 대기 2대는 정지 자세로 두는 식이 안전.
- **로봇 에셋을 고치면 MoveIt 설정도 같이 바뀌어야 한다.** 그래서 URDF 를 한 곳에만 둔다:
  `mobile_manipulator_set/assets/ridgeback_ur10e_2f140.urdf` (또는 새 `repair_description`) = 원본 →
  Isaac 은 이 URDF 를 URDF Importer 로 USD 변환, MoveIt 은 같은 URDF · SRDF 사용. 에셋 수정은 URDF 에서 한 번만.
  지금 Isaac 장면의 robot1 은 URDF 와 관절 이름이 같으므로(`ur_*` · 그리퍼) 이 방식으로 바로 갈 수 있다.

### 강화학습 (○ · 확장)

`mobile_manipulator_set` 의 MuJoCo 재생에 **파지 보정 훅(닫기 시점 ±150 ms · 부품 위치 오차)** 이 이미 있다 → Gymnasium 환경으로 감싸 오프라인 학습 → 결과 정책을 Isaac 파지 타이밍에 적용.
시연 경로에 넣지 말고 **"시뮬 간 전이(MuJoCo → Isaac) 실험" 으로 별도 결과 슬라이드**가 현실적.

### 협동

- 페어(대기 · 동기화)와 협동 범퍼(`CooperativeTransport` 브리지 · Isaac 실행기)는 #51 로 들어왔다. 남은 것은 관제 전체 사이클과 정지 · 격리 경로의 실환경 확인이다.
- RMF 백엔드는 기본으로 협동 운반을 거절한다. `rmf.launch.py cooperative:=true`(L3-C)면 RMF 가 두 대를 집결 지점까지 보내고 그 뒤는 협동 실행기가 맡는다 (단위 시험만).

## 관제 · Open-RMF

#55(L1 · L2)로 nav graph · fleet adapter 연결(`rmf.launch.py`) · 요청 원장 · RMF 인터락이, #60 · #70(L3-A)로 장비 구역 → lane closure 가, #62(L3-B)로 Dispatcher 입찰 배정이, #61(L3-C)로 협동 운반 집결이 들어왔다. 각 단계의 검증 수준은 위 「지금까지」 표, 실행 · 제한은 [RMF 실행](../repair_openrmf/RMF_RUNBOOK.md).
남은 것: Isaac 실주행 검증, `stock` · `waste` 목적지(지도 여유 부족), RMF lift · RMF Web (○).

## 장비

| | 지금 | 남은 것 |
|---|---|---|
| 리프트 1 · 2 | 관제 · GUI · 웹 · DB · Isaac `LiftMotion` · `pc_a` 기본 포함 · Isaac 승강 확인 | 관제 시나리오 자동 연동 |
| 차량 2대 · 주차 | 관제 · 화면 · fake · Isaac `VehicleMotion` · car_1 입고 · 출고 각 1회 확인 | car_2 입고 지면 경계 · 출고 반복 |
| RMF 연동 | `zone_lanes:=true` 면 구역 잠금 = RMF lane closure (Fake 확인) | Isaac 확인 |
| 지게차 | #64 에서 제거 | — |

## 외부 레포 연결 방식

`repair.repos` 에 두 레포를 (주석으로) 적어 두었다. 쓰기로 하면 주석을 풀고 `source setup_env.sh` → `<ws>/src/` 에 같이 받아진다.
- `mobile_manipulator_set` 은 ROS 패키지라 같이 빌드된다 (Gazebo · MoveIt 의존성은 실행할 때만 필요).
- `OpenRMF_Jazzy_Demo` 는 자체 스크립트 프로젝트라 **워크스페이스 밖에서 따로** 돌린다. fleet adapter 는 별도 저장소 `repair_rmf`.

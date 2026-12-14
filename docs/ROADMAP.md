# 로드맵 · 현재 상태와 남은 일

> [PR #51 통합 상태](PR51_BASELINE.md) · [실행 매뉴얼](PR51_RUNBOOK.md) · [RMF 실행](RMF_RUNBOOK.md)

## 지금까지

| PR | 내용 | 확인 수준 |
|---|---|---|
| #51 실행부 | unified 장면 · 베이스 트레이 · 손목 RGB-D + YOLO Detect · 물리 파지/하역 · 협동 운반 브리지 | robot1 드릴 한 사이클 Isaac 확인 · 2대 · 협동 전체 사이클 미확인 |
| #54 팔 응답 | 2대 `arm_result` 유실 차단 · 접기 실패는 실패 응답 · 불확실한 팔 재시도 금지 | 시험 기록 · 단위 시험 |
| #55 RMF L1+L2 | `move_backend:=rmf` 로 robot1 · 2 이동을 Open-RMF 가 조율 (기본값은 `reservations`) | 단위 시험 · Fake 2대 · 실주행 미확인 |
| 정리 | 장비 bridge 기본 포함 · 트레이 패스스루 삭제 · Detect 중에만 관측 자세 · 접기 시간 sim 기준 | CPU · Fake · GPU 미확인 |

## 남은 일

1. **2대 전체 사이클**: Isaac + Nav2 에서 robot1 · 2 요청 → 하역 → 회수 → 복귀, 협동 범퍼 포함
2. **RMF 실주행**: 2대 교차 · 대기 자리 간격 · 정지 확인 ([RMF 실행](RMF_RUNBOOK.md) 「알아둘 동작」)
3. **공구상자 / 박스** (#52): 장면 · 배치 작업 반영
4. **능력 기반 배정**: 로봇이 할 수 있는 작업(장착 · 적재 · 상태)을 보고 배정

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
- RMF 백엔드는 협동 운반을 거절한다 (`reservations` 로 실행).

## 관제 · Open-RMF

#55 로 nav graph · fleet adapter 연결(`rmf.launch.py`) · 요청 원장 · RMF 인터락이 들어왔다. 실행 · 제한은 [RMF 실행](RMF_RUNBOOK.md).
남은 것: 실주행 검증, `stock` · `waste` 목적지(지도 여유 부족), RMF lift · RMF Web (○).

## 장비

| | 지금 | 남은 것 |
|---|---|---|
| 리프트 1 · 2 | 관제 · GUI · 웹 · DB · Isaac `LiftMotion` · `pc_a` 기본 포함 | Isaac 에서 실제 확인 |
| 지게차 | 관제 · 화면 · fake | Isaac `ForkliftMotion` |
| 차량 2대 · 주차 | 관제 · 화면 · fake · Isaac `VehicleMotion` | Isaac 에서 실제 확인 |

## 외부 레포 연결 방식

`repair.repos` 에 두 레포를 (주석으로) 적어 두었다. 쓰기로 하면 주석을 풀고 `source setup_env.sh` → `<ws>/src/` 에 같이 받아진다.
- `mobile_manipulator_set` 은 ROS 패키지라 같이 빌드된다 (Gazebo · MoveIt 의존성은 실행할 때만 필요).
- `OpenRMF_Jazzy_Demo` 는 자체 스크립트 프로젝트라 **워크스페이스 밖에서 따로** 돌린다. fleet adapter 는 별도 저장소 `repair_rmf`.

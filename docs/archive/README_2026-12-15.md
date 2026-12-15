# rokey10_b2_3rd_project · 정비소 어시스턴트 로봇

> 기준: PR #75 브랜치 `fix-new-items-integration` (`425a7c1`, 2026-12-15). 기능별 **구현 완료**와 **실제 검증 완료**(근거 포함)는 [로드맵 「지금까지」](docs/ROADMAP.md#지금까지) 표 하나에 모은다.
> 실제 검증의 최고 수준은 Isaac Sim 시뮬레이션이며 실물 로봇 검증은 없다. PR #51 기준 Isaac robot1 드릴 한 사이클은 마지막 반납에서 `T001 FAILED`로 끝났다([실측](experiments/pr51_integration/run_20261215_teamlead_robot1/report.md) · [PR #51 통합 상태](docs/PR51_BASELINE.md)).

Isaac Sim 디지털 트윈 정비소에서 모바일 매니퓰레이터 4대가 작업자에게 부품·공구를 가져다주고,
정비가 끝나면 폐부품 회수와 공구 반납까지 하는 다중 로봇 시스템. (ROKEY 10기 B조 2팀 · 협동 3)

## 구성 및 담당

| 파트 | 담당 · 실행 위치 | 역할 |
|---|---|---|
| [repair_interfaces](repair_interfaces/README.md) | 은정 · PC A/B/C 공통 | ROS 메시지, 서비스, 액션 |
| [repair_common](repair_common/README.md) | 은정 · PC A/B/C 공통 | 토픽 이름과 장소·로봇·품목 설정 |
| [repair_control](repair_control/README.md) | 은정 · PC B | 배정(품목 장착 조건 = 로봇 장착), 재고 정책, 관제 FSM, 이동 백엔드(reservations · Open-RMF) |
| [repair_database](repair_database/README.md) | 은정 · PC B | 관제 프로세스의 SQLite 저장(스키마 v9 · RMF 요청 원장 포함) 및 리포트 |
| [repair_gui](repair_gui/README.md) | 은정 · PC B | 관리자 PyQt 화면 |
| [repair_web](repair_web/README.md) | 은정 · PC B / 태블릿 브라우저 | 작업자 웹과 rosbridge |
| [repair_navigation](repair_navigation/README.md) | 우현 · PC A | MoveTo(`mode`: TRANSIT · WAIT · FINAL)와 Nav2 어댑터, 선택 센서 기반 오도메트리(`sensor_odom`) |
| [repair_manipulator](repair_manipulator/README.md) | 지환 · PC A | PickPlace와 팔 제어 (Isaac 팔 코드 `arm_link.py` · `arm_motion.py` 포함) |
| [repair_vision](repair_vision/README.md) | 지환 · PC C | 로봇 4대 공용 Detect |
| [repair_equipment](repair_equipment/README.md) | 상엽 · PC A | 리프트 1 · 2 · 차량 서버 (fake · Isaac bridge) · 관제 GUI 에서 수동 조작 |
| [repair_bringup](repair_bringup/README.md) | 은정 · PC A/B/C | PC별 실행, fake 통합, Open-RMF(`rmf.launch.py`) launch |
| [isaacpjt](isaacpjt/README.md) | 상엽(장면 · 스폰 · 에셋) · 지환(팔) · 우현(주행 그래프) · PC A GPU | Isaac Sim 장면과 표준 ROS 2 브리지 |

PC A는 Isaac과 주행·팔을 맡고, PC B는 관제·DB·화면을 실행한다. PC C는 비전 서버를 실행한다.
로봇은 robot1 · robot2 가 투핑거 그리퍼, robot3 · robot4 가 흡착(`robots.yaml` `hardware`)이고, 관제는 품목의 `requires`와 맞는 로봇에만 배정한다. 품목은 기존 공구 3종 · 부품A · 폐부품 · 앞 범퍼(2대 협동)에 신규 7종(공구상자 A · B, 전구박스, 엔진오일통, 워셔액통 → 그리퍼 / 재고박스 소 · 대 → 흡착)이 더해졌다. 신규 7종은 관제 · GUI · 웹 · DB 까지 연결됐고 초기 재고 0 이며, 비전 매핑 · Isaac 파지는 아직 없다.
장비(리프트 1 · 2 · 차량 2대)는 관리자 GUI · 작업자 웹 · CLI 에서 수동 조작한다 ([장비](docs/EQUIPMENT.md)).
이동은 기본 `reservations` 이고, Open-RMF(L1 · L2 이동 조율, L3-A 구역 lane closure, L3-B 입찰 배정, L3-C 협동 집결)로 바꿔 실행할 수 있다 ([RMF 실행](docs/RMF_RUNBOOK.md)).

**처음이면 [환경 세팅 · 실행](docs/SETUP.md) → 내 할 일은 [MERGE.md 「1차」](docs/MERGE.md) → 큰 그림은 [로드맵](docs/ROADMAP.md).**

[아키텍처](docs/ARCHITECTURE.md) · [인터페이스](docs/INTERFACES.md) · [DB](docs/DATABASE.md) ·
[장비](docs/EQUIPMENT.md) · [RMF 실행](docs/RMF_RUNBOOK.md) · [센서 입력](docs/SENSOR_INPUT_CONTRACT.md) · [테스트](docs/TESTING.md) · [통합 절차](docs/MERGE.md) · [로드맵](docs/ROADMAP.md)

## 빠른 시작 — 노트북 한 대로 전체 흐름 (fake)

설치는 [SETUP](docs/SETUP.md) 「1. 설치」. 설치가 끝났으면:

```bash
source ~/3rd_project_ws/src/repair_project/setup_env.sh b local
ros2 launch repair_bringup fake_all.launch.py equipment:=true     # 관제 + 관리자 GUI + 로봇 4대 · 비전 · 장비 fake
```

GUI 에서 부품A + 드라이버 체크 → 작업 요청 → 로봇 2대가 가져와 트레이에 놓고 **작업장 옆 대기 칸에서 대기** →
"정비 중" 이 되면 정비 완료 → **같은 로봇**이 폐부품 · 드라이버를 회수 · 반납 → 복귀.
정비구역당 진행 중 작업은 1건. 축소판(두고 바로 복귀 → 회수 때 재배정)은 `locations.yaml` 의 `scenario.after_deliver: return`.
실패 테스트: `ros2 param set /robot1/fake_pick_place_server fail_rate 0.5`

| 화면 | 관리자 GUI (PyQt) | 작업자 웹 (태블릿) |
|---|---|---|
| 실행 | `pc_b.launch.py` (기본) | `pc_b.launch.py web:=true` → `http://<PC B IP>:8080` |
| 배치 | 왼쪽 상태판 · 가운데 현황 · 오른쪽 조작 | 왼쪽 로봇 · 가운데 맵 · 작업 · 오른쪽 지시 · 장비 |
| ROS 없이 미리보기 | — | `cd repair_web/web && python3 -m http.server 8080` → `?demo=1` |

DB(`~/.ros/repair.db` · fake 는 `/tmp/repair_fake.db`): `ros2 run repair_database db_report` · [DB 문서](docs/DATABASE.md)

### CLI (GUI 없이)

```bash
ros2 run repair_control cli status                    # 로봇 · 작업 · 장비 · 재고
ros2 run repair_control cli request part_A driver     # 작업 지시 (자동 배정)
ros2 run repair_control cli request driver --robots robot1   # 로봇 지정
ros2 run repair_control cli done T001                 # 정비 완료
ros2 run repair_control cli cancel T001               # 작업 취소
ros2 run repair_control cli summon robot3 lift_1_wait # 소환
ros2 run repair_control cli equip lift_1 raise        # 장비 (equipment.yaml · stop 은 정지)
ros2 run repair_control cli estop on                  # 해제는 estop off
ros2 run repair_control cli stock part_A 3            # 재고 +3
ros2 run repair_control cli stock stock_box_s 1       # 신규 품목은 재고 0 → 보충 후 요청
ros2 run repair_control cli request stock_box_s       # 흡착 로봇(robot3 · 4)에만 배정
ros2 run repair_control cli smoke                     # 한 사이클 자동 확인
```

## 테스트

`./test.sh` (단위 · 빌드 전에도 됨) · `./test.sh --smoke` (fake 한 사이클). yaml 을 고쳤으면 PR 전에 꼭 `./test.sh`. 자세히는 [TESTING](docs/TESTING.md).
fake 통과가 실제 환경 성공을 뜻하지는 않는다 — 접점(이름 · 메시지 · 순서) 확인용.

## 인터페이스

GUI와 웹은 `/control/status`를 구독하고 `/work/request` 등 관제 서비스를 호출한다.
관제는 `/robotN/move_to`, `/robotN/pick_place`, `/vision/detect`, `/cooperative_transport`, `/<장비>/equipment_task`를 사용한다. RMF 모드에서는 `/task_api_requests` 와 `/repair_rmf/*` 토픽이 더해진다.
요청·응답 필드, namespace, Isaac 표준 토픽은 [인터페이스 문서](docs/INTERFACES.md)를 참고한다.

## 협업 · 통합 규칙

[CONTRIBUTING.md](CONTRIBUTING.md) 「흐름」 · 「통합에 꼭 지킬 것」. 핵심: 작업 하나 = 브랜치 하나 = PR 하나 · main 직접 push 금지 · 인터페이스가 바뀌면 공지 후 모두 클린 빌드.

## 설계 규칙

1. **이름은 `repair_common/names.py` 에서만.** 토픽 문자열 하드코딩 금지.
2. **기능 노드끼리 직접 통신 금지.** 비전 ↔ 팔도 관제를 거친다.
3. **Isaac 은 표준 메시지만.** `repair_interfaces` 는 isaac_python 에서 import 안 됨.
4. **로봇 = namespace 1단** (`/robot1/...`). `/robot1/arm/...` 처럼 더 쪼개지 않는다.
5. **`repair_interfaces` 수정은 은정이 공지 후 반영.** 세 PC 가 같은 버전이어야 통신된다.
6. **한 장소 = 한 로봇.** 관제가 목적지를 예약하고, 차 있으면 그 장소의 `wait` 지점에서 기다린다 (`reservations.py`).
7. **좌표 · 장소 이름은 `locations.yaml` 하나.** 장소 이름은 나중에 RMF waypoint 이름이 된다.
8. **차량은 Nav2 없이 정해진 길로 달리고 로봇을 피하지 않는다 → 동선 안전은 관제 책임.** 움직이는 동안 동선 구역(`locations.yaml` `zones`)을 잠그고, 로봇이 있으면 명령을 거절한다 ([장비 · 동선 잠금](docs/EQUIPMENT.md#동선-잠금-차량)).
9. 장면 · 에셋 USD 는 git 에 올린다 (상대경로 · 파일 하나 100 MB 이하). 장면 USD 는 병합이 안 되니 고치기 전에 공지. 모델(`.pt`) 은 드라이브 공유.

## 1차 통합 목표 (12/14 기록)

> 12/14 기준 계획이다. 지금 남은 일은 [로드맵 「남은 일」](docs/ROADMAP.md#남은-일).

로봇 4대 spawn · robot1 · robot2 동시 출동 · **진짜 인식 + 실제 파지**로 부품A + 드라이버 운반 → 작업장 옆 대기 → 정비 완료 → 같은 로봇이 회수 → 복귀 한 사이클.
파트별 할 일 · 완료 기준 · 집 PC 단독 테스트 순서는 **[docs/MERGE.md 「1차」](docs/MERGE.md)** 에 있다. 주말에 각자 본인 PC 에서 완료 기준까지 확인하고 PR.

| 누구 | 1차까지 |
|---|---|
| **지환** | 손목 카메라 토픽 · `detect_server.py` 진짜 구현 · 실제 파지 (`grasp_mode: physics`) · 놓을 곳 prim 기준 놓기 |
| **우현** | robot1 · 2 Nav2 동시 주행 (여유 되면 4대) · `stock` · `waste` · `*_wait` 실제 좌표 · 작업장 대기 칸 2개 · 라이다 팔 필터 |
| **상엽** | 4대 spawn 확인 · 장면에 부품A · 드라이버 · 폐부품과 놓을 곳 prim 배치 · 드라이버 에셋 → 리프트 2대 ([장비](docs/EQUIPMENT.md)) |
| **은정** | 재고 최소치 알림 (DB 작업과 같이) · 통합 날 `pc_a` · `pc_b` 의 `robots:=` 일치 확인 (대기 모드 · 장비 · 정비구역 · 1차 launch · 동선 잠금 · OFFLINE · 재시작 정리 · 재시도 간격 · 배터리는 완료) |

0.5차 (12/11 · robot1 · 소환 방식 축소판 한 사이클 SUCCESS · 팀 내부적으로는 0.3차) 기록은 [MERGE.md 「기록」](docs/MERGE.md#기록--05차-1211--성공).

## 과거 설계 결정 (12/11)

- [x] **TF 규칙**: TF 토픽을 namespace 안으로 `/robotN/tf`, `/robotN/tf_static`. 프레임 이름엔 접두사 없음 (`map` · `odom` · `base_link` · `laser`). Nav2 bringup 의 `/tf → tf` remap 과 맞음
- [x] **팔 (0.5차 ~ 1차)**: Isaac 이 팔 동작을 직접 실행, `pick_place_server` 는 액션 ↔ `/robotN/arm_cmd` · `arm_result` (std_msgs/String) 번역. 형식은 [인터페이스 문서](docs/INTERFACES.md). IK → `joint_command` 방식은 1차 이후 (지환) → MoveIt 계획은 [로드맵](docs/ROADMAP.md#moveit--최종-목표-)
- [x] **장비 동선 (12/12)**: 차량은 Nav2 미사용(경로 주행) · 관제가 구역 잠금 · 로봇 있으면 거절 팝업 · 이동 중 GUI · 웹 경고 띠. 자동 대피(로봇 양보) · Nav2 Keepout Filter 는 2차
- [x] **에셋 공유**: USD 는 git (12/12 변경 · 통합 장면 포함) · `.pt` 는 드라이브
- [ ] 측위: AMCL 우선 → 시뮬에서 안 잡히면 Isaac 정답 위치로 `map → odom` 고정 (가상 측위) → 천장 카메라 + 태그는 확장 후보
- [ ] 인식 재확인 단계 (pre-grasp 에서 한 번 더 Detect) — 비전 진짜 붙일 때
- [x] 통합 기준에서는 손목 카메라를 설정하고 구독 시 발행한다.

## ROS_DOMAIN_ID (팀 배정 136 ~ 142)

| 용도 | ID |
|---|---|
| 통합 · 기본값 (`setup_env.sh`) | 136 |
| 상엽 GPU 단독 | 137 |
| 우현 GPU 단독 | 138 |
| 상엽 개인 · 우현 개인 | 139 · 140 |
| 은정 개인 · 지환 개인 | 141 · 142 |

단독 테스트는 **모든 터미널에서 같은 번호**로: ROS 터미널은 `source setup_env.sh a` 뒤 `export ROS_DOMAIN_ID=<ID>`, Isaac 은 `ROS_DOMAIN_ID=<ID> isaacpjt/repair_shop/run_isaac.sh`.
같은 네트워크에서 같은 ID 로 robot1 을 각자 띄우면 토픽이 섞인다.

## Open-RMF

`rmf.launch.py`(`move_backend:=rmf`)를 고르면 관제 예약은 그대로이고 이동 요청만 RMF 를 거쳐 기존 `/robotN/move_to` 로 주행한다. 기본 fleet 은 `robot1`·`robot2`(`robots:=` 로 4대까지). 기본값은 `reservations`.

| 단계 | 켜는 법 | 구현 | 검증 |
|---|---|---|---|
| L1 · L2 이동 조율 | `rmf.launch.py` | #55 | 단위 · Fake 2대 |
| L3-A 장비 구역 → lane closure | `zone_lanes:=true` | #60 · #70 | 단위 · Fake 2대 |
| L3-B Dispatcher 입찰 배정 | `allocator:=rmf_bid` | #62 · #72 | 단위 · Fake 2대 |
| L3-C 협동 운반 ↔ RMF | `cooperative:=true` | #61 | 단위만 |

Isaac 실주행에서는 아직 어느 단계도 확인하지 않았다.
실행 · 제한은 [RMF 실행](docs/RMF_RUNBOOK.md), fleet adapter 는 별도 저장소 `repair_rmf`(pin: `repair_common/config/rmf_policy.yaml`).

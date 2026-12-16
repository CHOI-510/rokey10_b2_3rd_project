# 공구상자 몸통 수직 파지 → 트레이 홈 넣기 시험

PR #65 의 공구상자 USD(`assets.yaml` 의 `toolbox_A` · `toolbox_B` · 폭 110 mm · 손잡이 없음)를
robot1 의 2F-140 이 **위에서 수직으로 몸통을 집어** 베이스 트레이의 `slot_toolbox_A/B` 에 넣는 standalone 시험.
ROS · HMI · RMF 를 거치지 않는다. 관제가 주는 입력은 상자 '보관 위치' xy 뿐이고, 상자 위치·자세는 손목 D455 깊이 영상(CV)으로 찾는다 (GT 는 판정·기록에만 사용).

## 실행
```bash
cd <repo>
ISAAC=~/isaacsim isaacpjt/repair_shop/toolbox_grasp/run.sh --out /tmp/tb_A0 [--item toolbox_B] \
  [--occupied toolbox_B]                                  # A 를 넣을 때 B 홈에 상자가 이미 있음
  [--xy-noise 0.03 -0.02 --yaw-noise-deg 10]              # 배치 교란 (CV 가 찾아야 함)
  [--record 0.1]                                          # GIF 용 프레임을 OUT/frames/ 에 저장 (시뮬 0.1 s 간격)
  [--trace-slot --contact-log]                            # 홈 삽입 진단 (상자-홈 상대 위치 · 기울기 · 접촉점)
```
출력(`--out`): `hook_log.txt`(전체 로그) · `result.json`(판정·CV·계획·최종 오차) · `cv_handle.png` · `wrist_rgb.png` · `final_iso.png` · `final_top.png`.
**판정은 `result.json` 의 `verdict` / 로그의 `RESULT:` 줄로 본다** (Isaac `python.sh` 는 실패해도 종료코드 0).

## 방법
1. 로봇을 보관 위치 앞 0.80 m 에 세운다 (더 가까이 서서 팔을 접어 팔꿈치가 상자·책상 위로 가게).
2. CV: 손목 D455 깊이 → 테이블 평면 위 점군 → 상자 윗면(최상단 6 mm 층) → PCA 로 중심 · 긴 축.
3. 파지: 팔꿈치-위 IK 해로 관절 이동 → 상자 위에서 수직 하강 → 닫힘축을 긴 축에 수직으로 두고 **윗면 아래 50 mm** 의 양쪽 긴 옆면을 조임 (정지 검출 + 예압) → 들기.
4. 운반: UR 베이스 축 공전 + 손목 yaw 동시 보간 → 홈 위 → 수직 하강 → 열기 → 위로 후퇴.
   **삽입 직전에 홈의 실시간 위치로 xy 를 보정한다** (아래 '알려진 사항' 참고).

판정: 들기 ≥ 0.05 m · 최종 xy ≤ 3 cm · 기울기 ≤ 5° · 바닥 높이 ±1.5 cm · 후퇴 완료.

## 알려진 사항 (발견 · 수정)
- 로봇 본체(AMR)가 팔 움직임에 밀려 **실행마다 홈 위치가 −7.5 ~ +11.8 mm 이동**한다 (실측). 홈 위치를 계획 시점에 한 번만 읽으면 홈 긴 변 여유(한쪽 약 7 mm)를 넘어 상자 끝 면이 끝벽에 걸려 기울어진다 (A 단독 12.5° · 3.7 cm 걸림, 보정 전 재현됨).
  접촉점은 홈 로컬 x=+168 mm(끝벽)·z=120 mm. 홈 구멍은 원점 기준 ±168 × ±80.5 mm 로 대칭이라 홈 형상 문제가 아님.
  → 삽입 단계(`slot_above`/`slot_down`) 시작 때 홈 실시간 위치와 계획 위치의 차이를 한 번 계산해 xy 목표에 더한다 (`--no-slot-track` 로 끌 수 있음).
  **실제 제어에서도 삽입 직전 실시간 홈 pose 를 쓰는 편이 안전하다.**
- 목표를 매 스텝 갱신하면 팔 궤적이 계속 재계획돼 수렴하지 못한다(`slot_above_failed`). 단계 시작 때 한 번만 계산해 고정한다.
- `--record` 는 프레임 캡처를 물리 스텝과 분리(`world.render()`)해야 한다. `world.step(render=True)` 로 캡처하면 클램프 정지 검출이 달라져 같은 조건이 `clamp_failed` 로 실패했다.
- 손잡이를 단 USD 를 쓰려면 `--no-body-grasp` 로 옛 걸기 흐름이 남아 있으나, 손잡이 파지는 반복 시험에서 안정적으로 들지 못해 PR #65 에서 손잡이를 제거했다 (진단 옵션 `--wedge`, `--handle-pad`, `--holder` 등은 손잡이 USD 전용).

## 한계 / 미검증
- 시뮬 물리만 · 조건당 1회 (통계 아님) · robot1 단독. 실물 · Nav2 정차 오차 · 다른 로봇/주행 · `run_sim`/`arm_link` 통합(실제 pick 명령 경로)은 **NOT TESTED**.
- 무효 조건: 위치 교란 `A xy +2/+3 cm`, `B xy +3/+2 cm` 는 파지 전에 상자가 이미 90° 기울어 있었다 (원인 미확인 · 책상 가장자리 초과 추정). 실패 기록으로만 남김.
- 손잡이가 없어 사람이 들거나 다른 그리퍼(흡착)로 집는 용도의 손잡이는 없다. 손잡이를 다시 달려면 그리퍼 손바닥과 겹치지 않는 높이(≈ 몸통 윗면 +0.05 m 이하)로 재설계 후 재시험 필요.
- 교육장 GPU 노트북(RTX 5080)에서 상자 A · B 를 각각 GUI · 헤드리스로 실행해 PASS 를 확인했다 (아래 '운반 모션'). 결과 기록은 AGENTS.md 의 실험 기록 형식(`tools/experiment/record_run.py`)으로 남길 것.
- **반대 방향(베이스 트레이에서 꺼내 작업자 트레이에 올리기)은 구현하지 않았다.** 이 도구는 선반 → 베이스 트레이 홈 방향만 다룬다.

## 운반 모션 (쥔 뒤 홈 위까지)
- 상자를 든 뒤 J1 공전 구간은 경유점마다 멈추지 않고, 경유점을 앞 해를 시드로 이어서 푼 관절 경로를 **한 번에(min-jerk) 연속 재생**한다. 같은 원호 경로를 따르지만 속도가 점마다 0 으로 떨어지지 않는다. 속도 상한은 `--carry-speed`(기본 1.2 rad/s). 이어서 푸는 IK 가 실패하면 기존 경유점 방식으로 자동 대체한다.
- `SmoothArmMotion` 은 매 물리 스텝마다 자체 보간기로 팔 목표를 덮어쓴다. 팔을 움직이는 코드는 반드시 `motion._plan_to` / `goto` / `goto_joints` 를 거쳐야 하고, `motion._command` 로 직접 쓴 값은 무시된다.
- 운반 고도 여유를 들어 올린 높이 +0.10 m → +0.03 m, 홈 위 정렬 대기를 1 s → 0.25 s 로 줄였다. 운반 시작 구간은 `--carry-blend-m`(기본 0.06 m) 안에 들면 멈추지 않고 다음 점으로 간다.
- GUI(`--gui`): 시작 시 로봇과 상자가 함께 보이는 시점으로 카메라를 맞추고, 물리는 `render=False` 로 돌리며 화면은 8 스텝(≈30 Hz)마다 따로 갱신한다. 매 스텝 렌더링하면 클램프 판정이 달라져 GUI 에서만 `clamp_failed` 가 났다.
- 노트북(RTX 5080) 결과, 상자 1개 기준 (헤드리스): A PASS 19.2 s · xy 0.98 cm · 기울기 0.3° / B PASS 20.0 s · xy 0.36 cm · 기울기 0.01°. 같은 조건 GUI A 는 PASS 19.2 s · xy 0.70 cm. 수정 전 GUI 는 31.1 s.

## 웨이포인트 스캔 → 접근 → 파지 시험 (`--waypoint-scan`)

임시 스캔 웨이포인트(`scan_waypoint.yaml`, Nav 담당자 확정 시 교체)에서 J1=0° 정면 관측 →
`toolbox_AB_seg_best.pt` 로 A/B 개별 검출(`scan_inference.py`) → 마스크+깊이로 위치 계산(`scan_geometry.py`) →
메카넘 주행으로 상자 앞 접근 → 기존 상공 깊이 CV 파지 → 트레이 적재.

```bash
./run.sh --out /tmp/tb_A --item toolbox_A --gui --current-scene --waypoint-scan --attempt-pick \
  --vision-weights ~/3rd_project_ws/data/models/toolbox_AB_seg_best.pt
# A 를 넣고 평행이동해 B 까지 (스캔은 1회, 같은 검출 결과 재사용)
./run.sh --out /tmp/tb_AB --item toolbox_A --items toolbox_A,toolbox_B --gui --current-scene --waypoint-scan --attempt-pick ...
```

- `choose_target()` 은 신뢰도 ≥ 0.35, 높이 0.30~0.90 m 후보만 쓴다 (바닥 근처 오검출 제외).
- `--search-mm 0` 이면 넣기 재시도 탐색을 끈다.
- `--record 0.25` 로 프레임 저장 후 `make_gif.py <run_dir>` 로 GIF 생성.
- 실행 로직은 `toolbox_grasp_sequence.py` 에 있고, `toolbox_body_grasp_test.py` 가 대상별로 `exec` 한다.

## 관제 편도 공급 (PR #106)

운영 경로는 기존 reservations/Nav2와 PickPlace를 사용한다. `toolbox_supply_only:=true`인 관제에 공구상자 A 또는 B 한 종류를 한 번에 요청하면 기존 공급 계획으로 배치 후 충전소까지 복귀하고, 같은 작업은 「편도 공급 완료」로 닫힌다. 일반 작업의 정책은 기존 설정을 따른다.

빌드한 동일 커밋의 ROS 환경에서 각 명령을 별도 터미널에서 실행한다. 개인 ROS 도메인은 모든 터미널에서 같게 설정한다. `TOOLBOX_WEIGHTS`는 실제 `toolbox_AB_seg_best.pt` 경로로 지정한다.

```bash
# Isaac 터미널
bash isaacpjt/repair_shop/run_isaac.sh --robots robot1
# ROS 터미널 1 · Isaac의 clock과 scan 수신 후
ros2 launch repair_bringup pc_a.launch.py robots:=robot1
# ROS 터미널 2 · 비전
test -r "${TOOLBOX_WEIGHTS:?toolbox_AB_seg_best.pt 경로 필요}"
ros2 launch repair_bringup pc_c.launch.py toolbox_weights:="$TOOLBOX_WEIGHTS" depth_fallback:=off
# ROS 터미널 3 · 관제 (실행 전 별도 DB 선택)
ros2 run repair_control control_node --ros-args -p robots:=robot1 -p toolbox_supply_only:=true \
  -p apply_demo_inventory:=true -p db_path:=/tmp/toolbox-supply.db
# ROS 터미널 4 · 장비 및 robot1 준비 후
ros2 run repair_control cli request toolbox_A --workplace lift_1 --robots robot1
ros2 run repair_control cli status
ros2 run repair_database db_report --db /tmp/toolbox-supply.db
```

YOLO 클래스 일치, PhysX 파지와 트레이 안착, 팔 수납 뒤 출발, 작업대 재파지 및 배치, 충전소 복귀, 관제와 DB의 작업 결과를 순서대로 확인한다. 별도 회수 명령은 발행하지 않는다. 운영 연결의 실제 Isaac 실행은 NOT TESTED다. 최신 장면의 접근 위치에서 가시성과 팔 도달성, 선택된 객체 인스턴스 일치, 트레이 정렬·안착은 첫 실행 확인 대상이다. 트레이에서 물체가 이동하면 계획한 재파지 위치를 임의 보정하지 않고 실패 처리한다.

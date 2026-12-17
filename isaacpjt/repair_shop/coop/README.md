# 두 로봇 협동 범퍼 인식 · 물리 마찰 파지 · 폐쇄 사슬 운반 · 수령 거치대 안착 (Isaac Sim 5.1)

> [PR #51 통합 상태](../../../docs/PR51_BASELINE.md) · [실행 매뉴얼](../../../docs/PR51_RUNBOOK.md)

두 대의 이동형 매니퓰레이터(`Ridgeback + UR10e + Robotiq 2F-140 + 손목 D455` × 2)가 픽업 거치대 위 자동차 전방 범퍼(`Front_Bumper.usd`, `8.0 kg`)를 손목 RGB-D 세그멘테이션으로 인식하고, **실제 물리 고무 마찰 파지(`attach` / `D6` / `teleport` 없음)** 로 들어 올린 뒤 **폐쇄 사슬(Closed-Chain) + Leader-Follower 대형 주행·회전**으로 이동하여 정비구역 수령 거치대에 안착시키고 퇴각한다.

| 파일 | 역할 |
|---|---|
| `coop_bumper_demo.py` | 2대 로봇 스테이지 구성, 런타임 CAD 하드웨어·거치대 조립, D455 RGB-D + Seg 인식, 순차 마찰 파지·들기, 폐쇄 사슬 주행 운반, 수령 거치대 안착·퇴각 상태 기계 및 실시간 충돌 감사(`CoopCollisionAudit`) |
| `robot_hardware.py` | 원본 팀 USD 무수정 런타임 하드웨어 조립(UR10e `+0.25 m` 받침대 라이저, 2F-140 공용 테이퍼 고무패드 `2→5 mm`, 4절 링크 mimic 강성·감쇠 보강) — 단일 로봇 매니퓰레이터(`perception`) 사양과 100% 동일 |
| `seg_bridge.py` | CPU 전용 `yolo26s-seg` 서브프로세스 추론 브릿지 (`CUDA_VISIBLE_DEVICES=""`, GPU 추가 VRAM `0 MiB`) |
| `dual_grasp_planner.py` | 임의 360° 거치 방위각 대응 3D 복셀 양방향 Trimmed ICP 점군-CAD 정합, 적응형 측면 정차 슬롯 계산, 후방 개방 날개 양팔 최적 파지 축 산출 |
| `leader_follower_ctrl.py` | 메카넘 대형 주행 제어(`MecanumFormationDriver`), Leader 실측 FK 기반 폐쇄 사슬 추종 및 비등방성 수평 어드미턴스(`LeaderFollowerCoordinator`), 3구간 대형 운반 궤적 생성(`FormationTransportController`) |
| `coop_items.yaml` | 협동 품목 메타데이터(`required_robots: 2`, `8.0 kg`), 픽업/수령 거치대 치수, 단일 로봇 공용 하드웨어 사양, 파지·운반 파라미터 |
| `run_case.sh` | Isaac Sim Python 실행 래퍼 (`ISAAC=<경로>`, `PG_GUI=1` 지정 시 GUI 실시간 표시 및 완료 후 창 유지) |

기존 `../clone_spawn.py`, `../arm_link.py`, `../perception/physics_collision.py` 를 그대로 사용한다.

---

## 1. 준비 (환경변수)

- 전방 팔 배치 USD (`../tools/make_robot_layout_usd.py` 생성본):
  - `COBOT3_FRONT_ARM_USD=<environment_setting_robot1_nav_05_front_arm.usd 경로>`
- 정비 부품 USD 에셋 폴더 (`Front_Bumper.usd`, `Sonata_Maintenance_V5.usda` 포함):
  - 저장소 내 `facility/repair_equipment/asset/`에 두 파일이 모두 포함되어 있어 미지정 시 자동 사용된다.
  - 별도 폴더를 쓸 때만 `COBOT3_SEG13_ASSET=<asset 폴더>` 지정.
- 세그멘테이션 추론 Python 및 학습 가중치(`yolo26s-seg`, 비전 파트 PR #34 공용):
  - `COBOT3_SEG13_WEIGHTS=<best.pt 경로>`
    - `.gitignore` 정책상 모델 가중치(`*.pt`)는 Git 제외 대상이므로 팀 외부 공유본(`yolo26s-seg` 13종 학습본)을 받는다.
    - 저장소 내 `robotics/repair_vision/models/best.pt`에 두면 환경변수 없이도 자동 탐색된다.
  - `COBOT3_SEG13_PYTHON=<seg13 venv python 경로>`
    - Isaac Sim Python과 분리해 CPU 전용(`CUDA_VISIBLE_DEVICES=""`)으로 `ultralytics`를 실행하는 가상환경이다.
    - 새 장비에서는 아래와 같이 생성할 수 있다:
      ```bash
      python3 -m venv ~/venv_seg13
      ~/venv_seg13/bin/pip install --upgrade pip
      ~/venv_seg13/bin/pip install ultralytics pillow numpy
      export COBOT3_SEG13_PYTHON=~/venv_seg13/bin/python
      ```
  - 참고: `best.pt` 없이 물리 파지·운반·안착만 먼저 확인할 때는 `--pose-source gt`를 사용할 수 있다(비전 인식 제외 대조군).
- Isaac Sim 설치 폴더:
  - `ISAAC=<isaacsim 폴더>`

---

## 2. CAD / 런타임 하드웨어 및 거치대 구성 (원본 팀 USD 무수정)

원본 팀 USD 파일은 직접 수정하지 않으며, 두 로봇(`/World/robot1` Leader, `/World/robot2` Follower) 모두 단일 로봇 매니퓰레이터 모듈과 **100% 동일한 런타임 하드웨어 사양**으로 메모리 레이어에서 조립한다.

1. **UR10e 받침대 라이저 (`--arm-raise 0.25`, `build_arm_pedestal` / `raise_arm_mount`)**
   - `ur_base_joint` `localPos0.z += 0.25 m`, `ur_base_link` 하위 강체 초기 높이 `+0.25 m`.
   - 구조 (총 높이 `0.247 m`, UR 베이스 밑면과 `3 mm` 간격 유지):
     - 하부 강판 플레이트 `0.24 × 0.24 × 0.015 m` (+ 시각 볼트 4개)
     - 알루미늄 압출 기둥 `0.14 × 0.14 × 0.217 m` (4면 T-슬롯 표현)
     - 삼각 보강 거싯 4개 (`0.045 × 0.090 × 0.010 m`, `convexHull` 충돌체)
     - 상부 어댑터 플랜지 `Ø0.20 × 0.015 m`
2. **Robotiq 2F-140 공용 테이퍼 고무패드 & Mimic 보강 (`attach_rubber_caps` · `configure_mimic_joints`)**
   - 좌/우 `gripper_{left,right}_inner_finger_pad` 내측면에 상단 `2 mm` → 손끝 `5 mm` (`--pad-cap taper --cap-layer 0.002 --cap-taper 0.003`, 약 `2.5°`) 사다리꼴 `convexHull` 고무패드 부착.
   - 4절 링크 mimic 관절 강성·감쇠 보강: `--mimic-freq 25000 --mimic-damping 0.7`.
   - 강체 비틀림 패치 접촉(`--pad-compliant-k 0.0`)으로 `8.0 kg` 전방 범퍼의 전방 무게중심 오버행 피칭 토크를 면내 비틀림 마찰로 지지한다.
3. **픽업 거치대 & 정비구역 수령 거치대 (`z = 0.25 m` H-프레임 안장 거치대)**
   - **픽업 거치대 (`/World/items/fixture_stand`)**: 상면 높이 `0.25 m`, 기둥 중심 간격 `0.76 m`(`u = ±0.38 m`), 안장 깊이 `0.50 m`. 범퍼 좌우 날개(`u = ±0.84 m`)가 허공에 개방되어 두 로봇이 양옆에서 간섭 없이 파지한다.
   - **수령 거치대 (`/World/items/fixture_place_stand`, `build_receiving_bumper_stand`)**: 정비 작업 구역에 배치되는 전달용 거치대로, 픽업과 동일한 높이(`0.25 m`)·기둥 간격(`0.76 m`, 로봇 차체 측면 진입 시 좌우 약 `40 cm` 여유, 재파지 호환)에 **광폭 고무 안장(`0.20 × 0.62 m`, `μ = 1.10`)과 외곽 저상 스토퍼 립(`16 mm`)** 을 적용해 폐쇄 사슬 하강 안착 및 후방 직선 그리퍼 이탈 시 걸림을 원천 배제한다.

---

## 3. 협동 파이프라인 요약 (6단계)

1. **스캔 동반 접근 (`Stage 1A`)**: `coop_items.yaml`에서 `required_robots: 2`를 확인한 뒤, Leader(`robot1`)와 Follower(`robot2`)가 팔을 접고 그리퍼를 개방(`0.0 rad`)한 상태로 거치소 전방 `1.50 m` 스캔 위치까지 메카넘 주행으로 접근한다.
2. **손목 D455 RGB-D + Seg 인식 및 3D 정합 (`Stage 2` → `Stage 1B`)**:
   - 근거리 자가 그리퍼 깊이 게이팅(`0.005 < depth < 0.44 m` 배경 중앙값 마스킹) 후 CPU `yolo26s-seg`로 양쪽 시점의 범퍼 마스크와 3D 점군을 추출한다.
   - `2.5 cm` 3D 복셀 균일화 + 양방향 80% Trimmed ICP로 임의 거치소 방위각 및 초기 놓임 오차(`dx, dy, dyaw`)를 정합하고, 인식된 범퍼 실제 좌표계에 맞춰 양옆 파지 정차 슬롯으로 재진입한다.
3. **양팔 최적 파지 축 산출 (`Stage 3`)**: 후방 개방 날개의 평탄 수직벽(`z_min + 0.335..0.360 m`, 최후단 안쪽 `35 mm`)에서 Antipodal 여유, CoM 균형, UR10e 도달성, 손목 D455 하향(`-Z`, 전완과 `180°` 반대) 무충돌 자세를 만족하는 최적 파지 쌍을 산출한다.
4. **순차 물리 마찰 파지 및 폐쇄 사슬 들기 (`Stage 4`)**:
   - 고공 외측 경유 자세를 거쳐 후방 날개에 직선 진입한 뒤, 빈손 패드 자기접촉 한계(`0.648 rad`) 아래인 `0.620 rad` 상한 내에서 날개 벽 하드스톱 정지각을 찾고 `+0.032 rad` 정적 탄성 예압을 잠근다(과압착 수박씨 이탈 및 패드 자기충돌 동시 차단).
   - Leader 실측 FK 기준으로 상대 변환을 잠그고 `+0.18 m` 수평 부양 및 공중 유지를 검증한다.
5. **폐쇄 사슬 + Leader-Follower 주행·회전 운반 (`Stage 5`)**:
   - 인식된 픽업 자세와 목적지 수령 거치대(`--place-xy`, `--place-yaw-deg`) 사이의 3구간 경로(`transport_retreat → transport_maneuver → transport_dock`)를 따라 두 베이스가 대형 주행·회전한다.
   - 실시간 **6-DoF 베이스 자세(기울기·바운스) IK 보상**(`--base-comp on`)과 **베이스 기준선 방위각 동기화 + 비등방성 수평 XY 어드미턴스**(`--follower-mode admittance`)로 주행·회전 중 내력 비틀림 없이 범퍼 수평을 유지한다.
6. **수령 거치대 안착 및 완전 퇴각 (`Stage 6`)**:
   - 수령 거치대 광폭 안장 위로 폐쇄 사슬 수직 하강 후 양쪽 그리퍼를 대칭 개방하고, 날개 후방 직선 이탈 → 상공 복귀 → 주행 자세 팔 접기 → 베이스 후진 퇴각까지 마친 뒤 `1.5 s` 무접촉 정지 안정성을 최종 판정한다.

---

## 4. 통합 기준 실행 예

```bash
cd isaacpjt/repair_shop/coop

# 1) 기본 전 구간 실행 (픽업 거치소 [-14.20, -5.33], 90° -> 수령 거치대 [-11.00, -4.85], 72°)
./run_case.sh --mode pick_transport_place --pose-source seg --grasp-mode friction \
  --base-comp on --follower-mode admittance

# 2) 초기 범퍼 변위·회전 오차(+6 cm, -3 cm, +6°) 및 임의 목적지 수령 거치대([-10.80, -5.10], 68°) 일반화 실행
./run_case.sh --mode pick_transport_place --pose-source seg --grasp-mode friction \
  --base-comp on --follower-mode admittance \
  --bumper-offset-x 0.06 --bumper-offset-y -0.03 --bumper-offset-yaw-deg 6.0 \
  --place-xy -10.80 -5.10 --place-yaw-deg 68.0

# 3) 제자리 인식·마찰 파지·들기 단독 실행
./run_case.sh --mode pick_lift --pose-source seg --grasp-mode friction

# 4) GUI 창으로 실시간 확인 (완료 후 20초 창 유지)
PG_GUI=1 ./run_case.sh --mode pick_transport_place --pose-source seg --grasp-mode friction
```

---

## 5. 검증 상태 (2026-12-14 · PR #35 동일 하드웨어 + 실제 마찰 파지 + Seg 인식)

- **정위치 픽업 → 회전 수령 거치대 운반·안착 (`[-14.20, -5.33], 90°` → `[-11.00, -4.85], 72°`)**: **PASS**
  - D455 + `yolo26s-seg` + 3D ICP 인식 오차: `8.31 mm / 0.46°` (`IoU 0.84 / 0.89`)
  - 마찰 파지 들기: `+18.01 cm`, 유지 처짐 `-0.88 mm`, 롤 `0.00°`, 피치 `0.18°`
  - 폐쇄 사슬 주행·회전 운반(`5.48 m`, `-18.0°` 회전): 최대 롤 `0.80°`, 양손 간격 오차 최대 `7.33 mm`, IK 실패 `0 step`
  - 수령 거치대 안착 및 퇴각: 위치 오차 **`24.56 mm` (`2.46 cm`)**, 방위각 오차 **`0.92°`**, 안착 롤/피치 `0.00° / 0.00°`, 퇴각 후 `1.5 s` 드리프트 `0.00 mm`, 전 구간 예상 밖 충돌 **0건**
- **초기 범퍼 변위·회전 오차(`+6 cm, -3 cm, +6°`) → 이동·회전된 수령 거치대(`[-10.80, -5.10], 68°`)**: **PASS**
  - D455 + `yolo26s-seg` + 3D ICP 인식 오차: `13.85 mm / 0.65°` (`IoU 0.96 / 0.89`)
  - 마찰 파지 들기: `+17.94 cm`, 유지 처짐 `-0.55 mm`, 롤 `0.10°`, 피치 `0.48°`
  - 폐쇄 사슬 주행·회전 운반(`5.54 m`, `-27.4°` 회전): 최대 롤 `0.46°`, 양손 간격 오차 최대 `7.17 mm`, IK 실패 `0 step`
  - 수령 거치대 안착 및 퇴각: 위치 오차 **`18.36 mm` (`1.84 cm`)**, 방위각 오차 **`1.00°`**, 안착 롤/피치 `0.00° / 0.00°`, 퇴각 후 `1.5 s` 드리프트 `0.00 mm`, 전 구간 예상 밖 충돌 **0건**

## 6. PR #36 재검증 및 결과 계약

`run_case.sh`는 Isaac 실행기가 0으로 종료되고 이번 실행 ID의 `result.json`이
`PASS`일 때 0을 반환한다. 실행기의 비정상 종료 코드(예를 들어 GNU timeout의
124)는 그대로 전달한다. 결과는 `$EXPERIMENT_RUN_DIR/artifacts`에 저장된다.
실행기가 Python을 시작하지 못한 경우에도 출력 경로에 쓸 수 있으면 래퍼가
`FAIL` JSON을 남긴다. `stdout.log`와 `stderr.log`에서 원인을 확인할 수 있다.
`wheel_zero_targets_sent`는 로봇별 0 바퀴 속도 목표의 기록이며, 물리적으로
정지했는지는 별도 측정이 필요하다.

### IsaacSim16 물리 재현

저장소 루트에서 1절의 환경변수를 IsaacSim16의 실제 경로로 설정한 뒤 아래를
실행한다(`COBOT3_SEG13_ASSET`은 기본값 `facility/repair_equipment/asset` 사용 가능,
`best.pt`를 `robotics/repair_vision/models/best.pt`에 두면 `COBOT3_SEG13_WEIGHTS`도
생략 가능). 실행별 기록 디렉터리는 자동 생성되며 두 실행은 순차적으로 진행된다.

```bash
: "${ISAAC:?Isaac Sim 설치 경로}"
: "${COBOT3_FRONT_ARM_USD:?전방 팔 USD 경로}"
: "${COBOT3_SEG13_ASSET:=$PWD/repair_equipment/asset}"
: "${COBOT3_SEG13_PYTHON:?Seg Python 경로}"
: "${COBOT3_SEG13_WEIGHTS:?best.pt 경로}"
export ISAAC COBOT3_FRONT_ARM_USD COBOT3_SEG13_ASSET COBOT3_SEG13_PYTHON COBOT3_SEG13_WEIGHTS

evidence_dir=$(mktemp -d /tmp/pr36-isaacsim16.XXXXXX)
record_coop() {
  local layout=$1
  shift
  python3 tools/experiment/record_run.py run --output "$evidence_dir" \
    --experiment "pr36_$layout" --issue '#36' --isaac-version 5.1 \
    --purpose '종료 코드와 안착·퇴각 물리 검증' --condition "$layout, IsaacSim16 GPU" \
    --config isaacpjt/repair_shop/coop/coop_items.yaml \
    -- bash isaacpjt/repair_shop/coop/run_case.sh \
    --mode pick_transport_place --pose-source seg --grasp-mode friction \
    --base-comp on --follower-mode admittance "$@"
}
record_coop default
default_rc=$?
record_coop offset \
  --bumper-offset-x 0.06 --bumper-offset-y -0.03 --bumper-offset-yaw-deg 6.0 \
  --place-xy -10.80 -5.10 --place-yaw-deg 68.0
offset_rc=$?
printf 'default=%s offset=%s artifacts=%s\n' "$default_rc" "$offset_rc" "$evidence_dir"
```

각 Run에서 종료 코드 0, 해당 Run의 `artifacts/result.json`의 `verdict=PASS`,
두 `collision_audit.*.unexpected_count=0`,
`place_metrics.place_stand_supported=true`,
`place_metrics.both_bases_retreated=true`를 함께 확인한다.

### 후속 관제 연동 설계

- **기존 세션 사용.** 관제에는 기존 `run_sim.py`의 스테이지와 `World`에
  연결되는 협동 작업 실행기가 필요하다. 독립 데모의 복제, 스테이지 열기,
  `World.reset()`, 앱 종료를 거치지 않고 기존 시뮬레이션 스텝에서 상태
  기계를 진행한다. 기존 두 articulation, 양쪽 D455, 그리퍼와 접촉 감사
  구성을 검증한 뒤 바인딩한다. USD 하드웨어 보강이 필요한 경우 작업 도중
  변경하는 대신 세션 준비 단계에 적용할 수 있는지 확인한다.
- **작업 요청.** ROS 2 액션 목표에 `task_id`, `leader_id`, `follower_id`,
  `item_id`, 픽업·수령 거치대의 `PoseStamped`를 사용한다. ID는 세션 설정의
  ROS namespace와 USD prim 경로에 매핑한다. 서로 다른 두 ID와 유효한
  프레임 변환을 확인한 뒤 거치대 자세를 Isaac 월드 좌표로 변환한다.
  로봇 현재 위치는 목표에 들어온 추정값으로 덮어쓰지 않고 작업을
  시작할 때 세션에서 읽는다.
- **진행·종료.** 액션 피드백에 `task_id`, 단계, 두 로봇 ID, 시각, 오류
  사유를 싣는다. 결과는 `SUCCEEDED`, `ABORTED`, `CANCELED`와 판정
  근거를 전달한다. 취소 요청 접수와 정지 확인을 별도로 보고한다. 바퀴
  0 명령을 낸 뒤 신선한 odom 또는 시뮬레이션 속도로 양쪽 정지가 일정
  시간 유지됐는지 확인하고, 파지 중에는 하중을 지지하는 안전 상태까지
  확인한다. 확인 시간 초과나 센서 손실은 정지 미확인으로 보고하고
  제어권을 유지한다.
- **제어권.** Nav2는 namespace별 `cmd_vel` 경로로, 협동 모듈은 Isaac
  articulation의 네 바퀴 속도 타깃으로 같은 로봇을 구동한다. 기존 Nav2
  `drive_gate`는 ROS 명령 경로에 있으므로 직접 articulation 쓰기를 막을 수
  없다. 두 로봇을 동시에 예약하고 Nav2 목표를 취소한 뒤, 이동 정지와
  ROS→바퀴 경로의 차단을 확인해야 한다. 팔의 기존 `joint_command` 또는
  `ArmLink`도 동시에 쓰지 않도록 예약한다. 작업 종료 후에는 양쪽의 정지
  확인과 안전 상태가 끝난 뒤 두 로봇 제어권을 반납한다. 정지 및 비상정지
  경로는 두 제어 경로 모두에 적용해야 한다.

# 공구상자 몸통 수직 파지 → 트레이 홈 넣기 시험

PR #65 의 공구상자 USD(`assets/toolbox/Toolbox_A/B_Gripper.usda` · 폭 110 mm · 손잡이 없음)를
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
- 반대 방향(작업자 트레이 → 로봇 트레이 → 책상 원위치)은 아래 '정리(반환) 시험 `--return-to-shelf`' 절에서 다룬다. 위 흐름(선반 → 홈)은 `--return-to-shelf` 없이 쓰는 기존 시험이다.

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


## 정리(반환) 시험 (`--return-to-shelf`)

작업자 트레이(Tray1) 위 공구상자를 **로봇 트레이 홈에 최대한 싣고 → 한 번에 운송 → 책상 원위치에 내려놓는다** (정리 요청의 공구상자 부분).
진열대 3종(쓰레기)은 탐지·기록만 한다 (파지·`spare` 홈 적재·폐기는 미구현).

```bash
cd isaacpjt/repair_shop/toolbox_grasp
ISAAC=~/isaacsim ./run.sh --out /tmp/ret_AB --return-to-shelf [--gui]          # 트레이의 A·B 모두
ISAAC=~/isaacsim ./run.sh --out /tmp/ret_A  --items toolbox_A --return-to-shelf # A 만
```

흐름 (`toolbox_body_grasp_test.py` 의 `--return-to-shelf` 분기)
1. **적재 반복** (`PHASE='load'`, `toolbox_grasp_sequence.py`): 트레이 위 45° 사선 스캔 → 두 모델(`toolbox_AB_seg_best.pt` · `retail_3cls_seg_best.pt`) 탐지 → 신뢰도 높은 쪽만 남기는 교차 클래스 억제 → 아직 안 실은 공구상자 중 가장 가까운 것 선택 → 상공 깊이 CV 몸통 파지 → 홈에 삽입. 하나 싣고 다시 스캔한다. 수직(90°)으로 보면 A/B 윗면이 비슷해 구분이 안 되므로 사선으로 본다.
2. **운송 1회**: 로봇 + 홈에 실린 모든 상자. 트레이 앞 → 책상 앞 장거리 이동은 시험에서 순간이동(`teleport_base`)으로 대체했다 (실제 = Nav2 주행).
3. **하역** (`PHASE='unload'`, `toolbox_unload_prelude.py`): 책상 앞(정차 0.80 m)에서 홈의 상자를 집어(홈 pose·상자 규격으로 파지점 계산 — CV 아님) 책상 원위치에 내려놓는다. 품목마다 책상 위 위치가 달라 하역 사이에 이동 자세 정리(`stow_before_move`)를 한다. 다음 상자 위치로 가는 같은 책상 앞의 짧은 이동은 순간이동 없이 **메카넘 4륜 속도를 직접 주는 단순 구동**(`desk_drive.MecanumDeskDrive`, 틱 단위 `step()` → `ArmTask` 에서 그대로 호출 가능)으로 간다.
4. **홈 걸림 복구** (`--recover-tries`, `toolbox_regrasp_prelude.py`): 삽입이 걸려 기울면 놓은 채 로봇 트레이를 스캔(`scan_slot_tilt`, 손목 깊이)해 기울기를 분석하고, 낮은 쪽을 파지해 살짝 들었다 놓은 뒤 다시 스캔해 확인한다. 바로 재시도하지 않는다.

공통: 공전 경로는 관절 연속성을 검사해 IK 분기 뒤집힘을 피한다 (`_chain_ok`, 후보 4개: 공전 방향 × 손목 π). 운반 높이는 먼 상자에서 팔 도달 한계를 넘지 않게 점진적으로 올린다.

환경: 책상 상판 0.45 m · 공구상자 y -8.08 m 는 환경 USD(`assets/environment_setting_robot1_nav_05.usd`)에 반영돼 있다 (이전에는 시험 세션에서만 보정). 옛 USD 이면 시험이 세션에서 보정한다.

일반화 인자: `--tray-base-pose X Y YAW` (트레이 앞 정차 pose) · `--desk-yaw` · `--desk-standoff` · `--scan-tilt-deg`. 시험 전용: `--inject-jam-mm` (걸림 강제).

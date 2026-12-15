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
- 교육장 GPU 실행은 NOT TESTED. 결과는 AGENTS.md 의 실험 기록 형식(`tools/experiment/record_run.py`)으로 남길 것.

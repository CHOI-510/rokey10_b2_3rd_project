# 공구상자 몸통 수직 파지 → 트레이 홈 넣기 (CV 기반) 검증

- 도구: `isaacpjt/repair_shop/toolbox_grasp/toolbox_body_grasp_test.py` (`run.sh`) · Isaac Sim 5.1 headless · 물리 240 Hz · ROS 없음 · robot1 단독
- 에셋: PR #65 `Toolbox_A/B_Gripper.usda` (폭 110 mm · 손잡이 없음, 세션 변환 없음) · main `418c6f1` 기준
- 모든 수치는 **시뮬레이션 물리(PhysX)** · 시간은 sim time · 조건당 1회 · 날짜 2026-12-15 (UTC 07:3x ~ 07:5x, 호스트 `dbwlghks321-MS-7D77`)

## 목적
관제가 주는 상자 '보관 위치' xy 만으로, 로봇이 손목 D455 깊이 영상에서 상자를 찾아 **위에서 수직으로 몸통을 집고** PR #52 베이스 트레이의 `slot_toolbox_A/B` 에 넣는다 (AI 인식 없음). 로봇 친화 환경(고정 홈) + 단순 파지 방향.

## 조건
- 가설: 삽입 직전에 홈의 실시간 위치로 xy 를 보정하면 A·B 단독 · 배치 교란 · 이웃 홈 점유 조건에서 홈 삽입에 성공한다.
- 판정(`result.json`): 들기 ≥ 0.05 m · 최종 xy ≤ 3 cm · 기울기 ≤ 5° · 바닥 높이 ±1.5 cm · 후퇴 완료. (`summary.json` 의 status 는 프로세스 종료코드 기준이라 항상 PASS 로 나오므로 **결과는 `logs/result.json` · `logs/hook_log.txt` 의 RESULT 줄**을 본다.)
- 교란: 상자 배치만 옮김(CV 가 찾아야 함 · 로봇 정차 위치는 보관 위치 기준 고정). 이웃 점유: 반대 홈에 상자를 미리 넣어 둠.

## 결과
| 조건 | run (디렉터리 `toolbox_body_grasp_<조건>/` · 해시) | 결과 | 최종 xy | z | 기울기 | yaw | 시뮬 시간 |
|---|---|---|---|---|---|---|---|
| A 단독 | `A0` · `99a4d5d5` | **PASS** | 1.0 cm | -0.6 mm | 0.25° | 0.4° | 31.1 s |
| B 단독 | `B0` · `24306008` | **PASS** | 1.3 cm | -0.4 mm | 0.01° | 0.0° | 32.7 s |
| A · xy +3/−2 cm · yaw +10° | `A1` · `61e2ccb4` | **PASS** | 1.2 cm | -1.5 mm | 0.04° | 0.1° | 31.5 s |
| A · xy −3/+2 cm · yaw −10° | `A2` · `34083a6a` | **PASS** | 1.6 cm | -2.1 mm | 0.07° | 1.0° | 30.4 s |
| B · xy −2/−3 cm · yaw −15° | `B1` · `78e9f30c` | **PASS** | 1.2 cm | -0.4 mm | 0.10° | 0.0° | 36.9 s |
| B · xy −3/+1 cm · yaw −8° | `B3` · `1b953002` | **PASS** | 0.1 cm | -0.1 mm | 0.07° | 0.5° | 37.6 s |
| A 를 넣을 때 B 홈에 상자 있음 | `AoB` · `4d48001f` | **PASS** | 1.0 cm | -0.8 mm | 0.14° | 0.6° | 31.1 s |
| B 를 넣을 때 A 홈에 상자 있음 | `BoA` · `b4fc6ffb` | **PASS** | 1.4 cm | -1.0 mm | 0.05° | 0.3° | 32.4 s |
| A · xy +2/+3 cm · yaw +15° (무효) | `A3_invalid` · `30fef235` | **FAIL** `td_down_failed` | — | — | — | — | 19.7 s |
| B · xy +3/+2 cm · yaw +12° (무효) | `B2_invalid` · `ff8e8cb0` | **FAIL** `td_down_failed` | — | — | — | — | 19.5 s |
| A 단독 + 프레임 저장(--record 0.1) | `A0_gif` · `54103e79` | **PASS** | 1.0 cm | -0.6 mm | 0.25° | 0.4° | 31.1 s |

- 유효 조건 **8/8 PASS** (최종 xy ≤ 1.6 cm · 기울기 ≤ 0.3° · z ±2 mm · yaw ≤ 1.0°). `A0_gif` 는 `A0` 와 같은 조건 · 같은 결과(프레임 저장이 물리에 영향 없음 확인).
- 무효 2건(`A3_invalid`, `B2_invalid`): 파지 전에 상자가 이미 기울어 있었다 (GT 초기 z 0.855 m = 정상 0.800 m + 5.5 cm, `td_pre_high` 시점 기울기 90°). 노이즈로 놓은 위치가 책상 가장자리를 넘은 것으로 **추정**(원인 미확인). 실패 기록으로만 남김.
- GIF: `toolbox_body_grasp_A0.gif` (A 단독, 0.4 s 간격 프레임 · 약 4배속 재생).

### 홈 삽입 실패 조사 (보정 전 A 단독 · 이 PR 의 도구에는 보정이 들어 있음)
보정 전에는 A 단독만 같은 설정에서 반복 실패(`placed_tilted` · 기울기 12.5° · 높이 +3.7 cm)했고 B·교란·점유는 통과했다 (스크래치 기록 · 비공유).
- 파지·운반은 정상(기울기 0.4°). 삽입 중 상자 높이 +102 mm 에서 접촉 시작 → 기울기 증가.
- 접촉점(홈 로컬): 끝벽 x=+168 mm · z=120 mm. 홈 구멍은 원점 기준 ±168 × ±80.5 mm 대칭 → 홈 형상 문제 아님.
- 원인: 훅이 홈 위치를 계획 시점 한 번만 읽었는데 로봇 본체가 이후 **홈 실시간−계획 = (−0.4, +8.1) mm** 이동 (B 는 ≈1 mm). 상자 끝 면과 홈 끝벽 여유가 한쪽 약 7 mm 라 8 mm 어긋나면 걸림.
- 보정: 삽입 단계 시작 때 한 번 계산해 고정한 오프셋을 xy 목표에 더함 (매 스텝 갱신하면 궤적이 재계획돼 `slot_above_failed`). 보정 후 위 8/8 PASS. 이동량(홈 실시간−계획, mm): A0 (−0.4, +8.1) · A1 (−1.5, −6.4) · A2 (+2.5, +11.8) · B0 (−0.6, +1.0) · B1 (0.0, −0.3) · B3 (−0.6, −0.8) · AoB (−0.3, +4.5) · BoA (0.0, +1.0).

## 코드 상태 (dirty 실행)
각 run 의 `metadata.json` 은 `dirty: true`, commit `418c6f1` (main) 이다. 실행 당시 시험 도구(`isaacpjt/repair_shop/toolbox_grasp/`)가 아직 커밋 전(untracked)이었고, **이 PR 의 해당 파일과 동일한 내용**으로 돌렸다 (실행 후 수정 없음). `dirty_paths` 의 나머지(작업 PC 의 자동 생성 장면 USD · 로컬 보관 중인 이전 실험 폴더)는 결과와 무관하다.

## 한계 (NOT TESTED 포함)
- 조건당 1회(통계 아님) · 시뮬 물리만 · robot1 단독. **실물, Nav2 정차 오차, 다른 로봇/주행, `run_sim`/`arm_link` 통합(실제 pick 명령 경로), 교육장 GPU 실행은 NOT TESTED.**
- 로봇 본체 이동량이 run 마다 다르므로(−7.5 ~ +11.8 mm) 실제 제어도 삽입 직전 실시간 홈 pose 를 써야 한다 (여유 ≈ 7 mm).
- 형상: 폭 110 mm · 손잡이 없음 한 가지만 검증. 손잡이를 다시 달면 그리퍼 손바닥과 겹침(재설계·재시험 필요). 폭 145 mm 원형은 2F-140 열림 간격(≈120–125 mm)보다 넓어 몸통을 집을 수 없다.
- 이전 손잡이 방식 시험(걸기 · 패드 · 쐐기 · 윗파지; 수십 회)은 안정적으로 들지 못해 폐기. 해당 run 은 작업 PC 로컬(`~/ws_toolbox_grasp_local/toolbox_handle_hook`, 약 79 MB)에만 있고 **공유되지 않음 · 이 PR 에 없음**. 첫 디버그 기록 일부는 **NOT RECOVERABLE**.
- 원본 긴 로그(`stdout-stderr.log`, run 당 약 1.5 MB)와 프레임 PNG 는 Git 에 넣지 않았다 (작업 PC 로컬: `~/ws_toolbox_grasp/experiments/toolbox_body_grasp/*/run_*/logs/stdout-stderr.log`).

## 재현
```bash
cd <repo>
ISAAC=~/isaacsim isaacpjt/repair_shop/toolbox_grasp/run.sh --out /tmp/tb_A0 --item toolbox_A
# 교란 / 점유 / 프레임 저장 예
... run.sh --out /tmp/tb_A1 --item toolbox_A --xy-noise 0.03 -0.02 --yaw-noise-deg 10
... run.sh --out /tmp/tb_AoB --item toolbox_A --occupied toolbox_B
... run.sh --out /tmp/tb_A0 --item toolbox_A --record 0.1
# 정식 기록: tools/experiment/record_run.py run --output experiments/toolbox_body_grasp ... -- run.sh --out DIR ...
```
증거: 각 run 디렉터리 `logs/`(hook_log.txt · result.json · final_top.png · 대표 run(A0·B0·무효 2건)만 final_iso.png · wrist_rgb.png · cv_handle.png) · `commands.sh` · `metadata.json` · `summary.json` · `resources.csv`.

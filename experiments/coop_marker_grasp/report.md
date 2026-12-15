# 협동 범퍼 운반: AI 범퍼 포착 → 마커 인식 → 파지 → 운반

## 목적

두 로봇(UR10e + Robotiq 2F-140, Ridgeback 베이스)이 범퍼 손잡이를 **시뮬레이터 좌표 없이** 잡고 끝까지 운반하는지 검증한다.
손잡이 위치를 정답(GT) 좌표로 읽던 기존 방식을 아래 인식 흐름으로 바꿨다.

1. 범퍼 거치대 앞으로 이동 (집결, 직접 `start` 명령. Nav2·RMF 경로 계산은 이번 범위 밖)
2. **AI 범퍼 포착**: 리더 손목 카메라(D455) 컬러+깊이 → seg13 YOLO 세그멘테이션 `front_bumper` → 범퍼 대략 위치·방향
3. **하드웨어 설정값으로 손잡이 위치 짐작**: 손잡이 장착 정보(`handles.marker_layout`)로 마커 위치를 계산
4. **마커 보기(2회 측정)**: 두 로봇이 각자 마커 위로 카메라를 옮겨 ArUco 인식 → 마커가 화면 가장자리면 가운데로 다시 겨냥해 재측정
5. 마커로 구한 범퍼 자세·손잡이 목 위치로 파지 계획 (GT 좌표 미사용) → 집기 → 들기 → 운반 → 내려놓기 → 손 빼기

## 조건

| 항목 | 값 |
|---|---|
| 호스트 | `dbwlghks321-MS-7D77`, RTX 4060 Ti 8 GB |
| 시뮬레이터 | Isaac Sim 5.1 **GUI 모드**(시연과 같은 실행), 물리 240 Hz, 렌더 약 30 Hz |
| 코드 | 브랜치 `fix/coop-bumper-transport`. T1–T3 및 이전 Run 은 기준 `4efe26a` + 작업 트리 수정(dirty), T4 는 rebase 후 커밋 `832c28a`(clean 이 아님: 시험 기록 문서만 미커밋). Run 별 `worktree.diff` 는 호스트 로컬에 있다 |
| 명령 | `/coop_cmd`에 `c1 start t1 robot1 robot2 bumper_pickup lift_1_tray charge_A charge_B` 직접 발행 (관제·Nav2 없음) |
| 시간 기준 | 시뮬레이션 시간. 실제(wall) 시간은 같은 GPU 에서 다른 Isaac 시험이 함께 돌아 참고용 |
| 파지 시험 | `COOP_STOP_AFTER_LIFT=1` (잡고 들기 → 6초 유지 후 일부러 중단, 종료 메시지 "진단 모드: 들기 후 중단"이 정상) |
| 평가 | 손잡이·범퍼 오차는 **시뮬레이터 정답(GT)과 비교한 평가 전용 값**이며 계획에는 쓰지 않는다 |

## 결과 요약

전체 표는 [results.csv](results.csv), Run 별 메타데이터·요약은 [runs/](runs/)에 있다.

### 최종 설정 (관측 거리 0.55 m + 바로 위 경유 + 마지막 하강 0.7 rad/s, 집결 간격 1.24 m)

| 시험 | 종류 | 결과 | 마커 보는 중 범퍼 이동 | 손잡이 위치 오차 (−쪽 / +쪽) | 비고 |
|---|---|---|---|---|---|
| H1–H3 (4661cbe9 · fdde6183 · 168c327c) | 잡고 들기 | 3/3 성공 | 0.1 mm | 1.2–1.4 / 0.6–0.7 mm | 들기 175 mm, H2 는 손을 손잡이 위로 옮길 때 범퍼가 2.4 mm 밀림 |
| G1–G3 (3b428e09 · a63d308c · 1505d4fd) | 잡고 들기 (간격 1.32 m) | 3/3 성공 | 0.1 mm | 1.3–1.7 / 0.6–0.7 mm | 간격은 성능에 영향 없음 → 1.24 m 로 환원 |
| **T1–T3 (01396256 · bd2afe26 · d3cbba2a)** | **끝까지 운반** | **3/3 성공** | 0.1 mm | 1.4–1.5 / 0.6–0.8 mm | 아래 표 |

| 운반 지표 | T1 | T2 | T3 |
|---|---|---|---|
| 안착 오차 (수평 / 높이 / 기울기) | 4.6 mm / 0.7 mm / 0.0° | 7.3 mm / 0.8 mm / 0.08° | 7.2 mm / 0.6 mm / 0.0° |
| 운반 중 숙임 (pitch) | −2.1…+1.8° | −2.6…+1.0° | −1.8…+2.9° |
| 운반 중 옆 기울기 (roll) | −1.05…+0.42° | −0.59…+0.35° | −0.75…+0.25° |
| 대형 추종 오차 최대 | 26.9 mm | 30.1 mm | 32.7 mm |
| 손 빼기 (L / F), IK 실패 | 379 / 379 mm, 0회 | 379 / 379 mm, 0회 | 379 / 379 mm, 0회 |
| 운반 구간 / 전체 (시뮬레이션) | 127.4 s / 231 s | 127.4 s / 231 s | 127.4 s / 231 s |
| 합격 기준 | 안착 10 cm · 3 cm · 5° | | |

**T4 (rebase 후 회귀 시험)**: `origin/main`(418c6f1)으로 rebase 한 코드(832c28a)에서 같은 시험을 1회 다시 실행했다 → 성공. 안착 8.3 mm / 0.7 mm / 0.0°, 손잡이 위치 오차 1.3 / 0.6 mm, AI 확신도 0.972.

GT 좌표로 잡은 이전 시험(H4, 같은 손잡이·GUI)은 안착 5 mm, 숙임 −2.1…+1.0°였다. 거의 같은 수준이다.

### 개발 중 시험 이력 (실패 포함)

![마커 관측 중 범퍼 이동량과 손잡이 위치 오차](bumper_disp_by_run.png)

그래프 원천: [results.csv](results.csv), 생성 코드: [plot_results.py](plot_results.py). 범퍼 이동량은 M9 부터 기록했다(그 이전 시험은 NOT RECOVERABLE).

| 시험 | 변경 | 결과 |
|---|---|---|
| M1 | AI 없이 거치대 설정값으로 마커 위치 짐작 | 성공, 오차 1.2 / 0.8 mm |
| M2 | AI 단계 추가(가까이서 내려다봄) | 실패: AI 마스크가 자기 그리퍼까지 포함 → 높이 66 cm 오차 → 관측 IK 실패 |
| M3–M5, M7 | 더 멀리 촬영 · 중앙 크롭 AI · 정지 확인 · 2회 측정 | 들기 성공, 오차 6–16 mm. 원인은 범퍼 이동(아래) |
| M6, M8 | — | 실패: 코드 오류 2건 (렌더 프로덕트 조기 해제 / 추적 코드가 주행 중 PhysX 텐서 뷰를 새로 만들어 시뮬 정지 → TIMEOUT) |
| M9–M10 | 범퍼 GT 자세·몸통·TCP 를 20 Hz 로 기록 | 마커 관측 단계에서만 범퍼가 움직임을 확인 |
| R1–R3, D1, D2, F2, F3 | 집결 간격 1.32 m 시도, 관측 자세 접근 경로 조정 | 범퍼 최대 27–682 mm 이동·13–116° 기울어짐. D2 는 범퍼가 쓰러져 마커 인식 실패 |
| D3, F1–F3 | 관측 거리 0.55 m + 위 경유 | 범퍼 이동 0.1 mm 로 줄었으나 F2·F3 은 27 / 46 mm 이동 (하강 오버슈트) |
| G, H, T | 하강 속도 0.7 rad/s 제한 | 이후 **9/9 범퍼 이동 0.1 mm** |

### 범퍼가 밀린 원인과 수정

범퍼 GT 위치를 0.05 s 마다 기록하고 두 로봇 TCP 와 대조해 두 원인을 찾았다.

1. 마커를 0.42 m 에서 보면 열린 그리퍼 끝이 손잡이 핀 위 몇 cm 까지 내려온다 → 관측 거리 0.55 m.
2. 관절 직선 보간 + 빠른 속도(자유이동 배율 1.6 → 2.56 rad/s)에서 관절 응답이 목표를 지나쳐 TCP 가 목표보다 약 30 cm 더 내려갔다 올라오며 범퍼를 친다 → 관측 자세 바로 위(+0.30 m)를 먼저 지난 뒤 마지막 하강만 0.7 rad/s.

몸통이 밀려 범퍼를 건드린다는 가설(집결 간격 1.32 m)은 효과가 없어 폐기했다(G 와 H 둘 다 성공).

## 한계 · NOT TESTED

- 반복 횟수가 적다(최종 설정 파지 6회, 운반 3회). 거치대·로봇 시작 위치는 같은 조건만 시험했다 → **위치·방향을 바꾼 시험은 NOT TESTED**.
- **F1 은 범퍼 이동이 없었는데도 손잡이 위치 오차가 8.9 / 11.8 mm, 간격 오차 +12.8 mm 였다**(들기는 성공). 마커 측정 자체의 흩어짐 가능성이 있으나 원인은 확인하지 않았다. 이후 G·H·T 9회는 모두 2 mm 이하.
- **GT 가 남아 있는 곳 (제안 3)**: 로봇 몸통 월드 위치(카메라 월드 자세 계산 포함)는 시뮬레이터 정답이다. 실제 적용 시 오도메트리/AMCL 이 필요하다. 손 위치는 관절각 정기구학(FK)으로 대체 가능하다. 운반 중 낙하 감시·안착 판정은 범퍼 GT 를 쓴다.
- 손잡이는 시뮬레이션에서 범퍼 강체에 단단히 붙어 있다(볼트 풀림·밀림 미모사).
- 시뮬레이션 영상에는 노이즈·블러·조명 변화가 없다. 실제 카메라에서는 인식 오차가 더 클 수 있다.
- 마커를 못 찾으면 좌표로 대체하지 않고 실패로 끝난다(3회 재시도 후). AI 포착이 실패하면 거치대 설정값으로 대체하고 `diag.marker_prior_source = stand_config_fallback` 로 기록한다.
- 관제·Nav2·RMF 경유 전체 시연 흐름은 NOT TESTED(직접 `start` 명령 사용). GUI 모드에서 시험했다.
- AI 범퍼 인식은 CPU 에서 한 번에 약 4 초이며 seg13 venv 의 별도 프로세스로 실행한다.

## 재현

```bash
cd ~/ws_coop_fix
# 잡고 들기 (진단 중단)
python3 tools/experiment/record_run.py run --output /tmp/coop_fix_runs --experiment coop_marker_grasp \
  --purpose "AI+마커 파지" --condition "관측 0.55 m, 위 경유, 하강 0.7 rad/s" -- bash -c \
  'COOP_STOP_AFTER_LIFT=1 COOP_SNAP_DIR="$EXPERIMENT_RUN_DIR/artifacts/snaps" \
   python3 tools/integration/coop_direct_check.py --gui --label H --timeout 900 --out "$EXPERIMENT_RUN_DIR/artifacts"'
# 끝까지 운반 (STOP_AFTER_LIFT 제거, 시간 제한 1500 s, GIF 저장은 COOP_GIF_DIR)
python3 experiments/coop_marker_grasp/build_results.py --src /tmp/coop_fix_runs
python3 experiments/coop_marker_grasp/plot_results.py
```

단위 시험: `./test.sh` (107 통과), `isaacpjt/repair_shop/coop` 에서 `python3 -m pytest -q` (17 통과, 마커 인식 합성 영상 시험 포함).

## 증거 위치

공유(Git): 이 폴더의 `report.md`, `results.csv`, `runs/*/{metadata.json,summary.json,coop_diag_no_series.json}`, 그래프와 생성 코드.

호스트 로컬(비공유, 재부팅 시 삭제 가능): `dbwlghks321-MS-7D77:/tmp/coop_fix_runs/{coop_marker_grasp,coop_marker_transport,coop_bumper_handle}/` — Run 당 약 4.5 MiB(`isaac.log`, `coop_trace.csv`, 스냅샷, 20 Hz 범퍼/몸통/TCP 시계열 `coop_diag.json`, `worktree.diff`). 접근: 해당 PC 에서 직접 열람하거나 담당자에게 요청.
사진·운반 GIF 는 claude.ai 아티팩트 페이지에 올려 두었다(작성자 계정 한정, 링크는 PR 설명 참고).

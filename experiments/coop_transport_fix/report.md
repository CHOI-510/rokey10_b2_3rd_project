# 협동 범퍼(본넷) 운반 낙하 원인 분리 — A/B 비교

## 목적

PR #43 통합 장면에서 두 로봇이 범퍼를 들어 빼낸 뒤, 다음 거치대로 가는 도중 오래 멈칫하다가 떨구는 문제의 원인을 가른다.
가설은 세 가지였다.

1. 긴 min-jerk 구간 때문에 출발이 매우 느리다.
2. 240Hz 물리 콜백이 렌더 주기(30Hz)로만 갱신되는 USD 자세를 읽어서 흔들린다.
3. 오래 들고 있는 동안 마찰 파지가 미끄러진다.

## 조건

| 항목 | 값 |
|---|---|
| 호스트 | `dbwlghks321-MS-7D77` (Ryzen 5 7500F, RTX 4060 Ti 8GB), Isaac Sim 5.1, ROS 2 Jazzy |
| 코드 | 브랜치 `fix/coop-bumper-transport`, 기준 `4efe26a` + 작업 트리 수정(dirty, diff는 각 Run `config/worktree.diff`) |
| 장면 | `run_sim.py --headless --play-on-start --robots robot1,robot2` (렌더 모드: 렌더 30Hz, 물리 240Hz, 렌더 1회당 물리 8회 → GUI와 같은 구조) |
| 명령 | `/coop_cmd`에 `c1 start t1 robot1 robot2 bumper_pickup lift_1_tray charge_A charge_B` 직접 발행 (관제·Nav2 없음) |
| 측정 | `coop_trace.csv`: 물리 4스텝(60Hz)마다 범퍼 자세(PhysX 텐서), 손가락 각, 두 TCP 간격, Leader 베이스 위치, 같은 시점 USD 값과의 차이 |
| 시간 기준 | `sim_s` = 시뮬레이션 시간, `wall_s` = 실제 경과 시간(실행기 생성 시점 기준) |

| 조건 | 자세 소스 | IK 주기 | 속도 프로파일 | 구간 병합 | 낙하 감지 |
|---|---|---|---|---|---|
| A 기존 (대조군) | USD Xform | 240Hz | min-jerk | 안 함 | 5cm (감지만 추가) |
| B 수정 | PhysX 텐서 | 120Hz | 가감속 1.5s + 정속 | 함 | 5cm |

## 결과

| 지표 | A 기존 | B 수정 | 참고: #36 단독 검증 (`fb24b89` default) |
|---|---|---|---|
| 최종 판정 | FAIL (운반 중 이탈 감지) | FAIL (운반 중 이탈 감지) | PASS |
| 그리퍼 정지각 L / F [rad] | 0.377 / 0.391 | 0.376 / 0.392 | 0.589 / 0.568 |
| 운반 시간 (시뮬레이션) | 98.5 s | 103.8 s | 약 34 s |
| 운반 시간 (실제) | 265.7 s | 212.5 s | — |
| 실시간 대비 속도 | 0.37배 | 0.49배 | — |
| 실패 전 이동 거리 (Leader 베이스) | 15.9 m | 28.3 m (마지막 진입 구간까지 도달) | 5.6 m (완주) |
| 최종 범퍼 피치 | 30.2° | 60.8° | 최대 6.9° |
| **이동 거리당 피치 증가** | **1.9°/m** | **2.15°/m** | 1.2°/m |
| USD 자세 지연 (운반 중, B에서 측정) | — | 최대 14.8 mm, 평균 6.8 mm | — |
| USD 자세 지연 (집결 주행 1.15 m/s, B) | — | 최대 37.5 mm | — |
| 두 TCP 간격 변화 | 1.689 ± 0.002 m | 1.685 ~ 1.695 m | — |
| 계획 운반 구간 합계 | 192.5 s | 108.8 s (후진 두 구간은 병합 조건 미충족) | — |

그래프는 [pitch_z_transport.png](pitch_z_transport.png)이고, 원천 데이터는 [transport_trace_downsampled.csv](transport_trace_downsampled.csv)(운반 구간, 1/15 다운샘플)다. 그래프 생성 코드는 [plot_pitch.py](plot_pitch.py)다.

### 해석

- **떨구는 직접 원인은 범퍼가 두 그리퍼를 잇는 축을 중심으로 앞으로 돌아가는(피치) 미끄러짐이다.** 두 TCP 간격은 그대로이고 롤은 ±1.4° 이내인데, 피치만 계속 커진다. 범퍼 무게중심이 파지선보다 앞에 있어서, 경첩처럼 앞으로 숙여지며 무게중심이 내려간다.
- **피치는 멈춰 있을 때가 아니라 주행할 때 늘어난다.** A에서 저속·정지 상태였던 44~68초 구간에는 피치가 19.3° 근처로 유지됐다. 이 구간은 min-jerk 감속 끝(약 0.16 m/s 이하)과 정지, 다음 구간의 느린 출발에 해당한다. 피치 증가량은 시간보다 이동 거리에 비례한다(A 1.9°/m, B 2.15°/m). 높이 그래프의 고주파 잡음(약 1cm)으로 볼 때 메카넘 주행 진동이 미끄러짐을 일으키는 것으로 추정한다.
- 따라서 가설 3("오래 들고 있어서")은 틀렸고, 주행 거리와 진동이 원인이다.
- 가설 2(USD 자세 지연)는 실제로 있었다(운반 중 최대 15mm, 고속 주행 중 38mm). 하지만 이를 고친 B도 m당 피치 증가가 비슷해서, 낙하의 주원인은 아니다.
- 가설 1(느린 출발)은 고쳐졌다. B는 같은 최고 속도(0.34 m/s)로 같은 시간 동안 1.8배 먼 거리를 갔고, 실제 시간 기준 속도도 0.37배에서 0.49배로 올랐다.
- #36은 5.6 m만 이동해서 피치 7°에서 끝났기 때문에 통과했다. 통합 경로는 약 29 m로, 같은 증가율이면 35~60°에 도달한다.
- 통합 장면의 그리퍼 정지각(0.38 rad)이 #36(0.59 rad)보다 훨씬 덜 닫혀 있다. 패드가 아닌 다른 부위로 닿거나 접촉 위치가 다를 가능성이 있다. m당 피치 증가도 #36의 약 1.7배다. **원인은 확인하지 않았다(NOT TESTED).**

## 한계

- 조건마다 1회씩만 실행했다. 반복성과 분산은 측정하지 않았다.
- GUI 실행은 하지 않았다. 헤드리스 렌더 모드로 같은 서브스텝 구조만 재현했다.
- 관제·Nav2(`start_nav2`) 경로는 NOT TESTED다. 직접 `start` 명령만 사용했다.
- 범퍼가 그리퍼 안에서 실제로 미끄러졌는지, 손목이 돌았는지는 그리퍼 자세를 기록하지 않아 구분하지 못했다. 다만 Leader 목표 자세는 yaw 외 회전을 명령하지 않는다.
- 몸통 월드 위치는 두 조건 모두 시뮬레이터 정답(Ground Truth)을 사용했다. 실제 적용 시에는 오도메트리나 AMCL 위치추정으로 대체해야 한다.
- 실행 메타데이터의 `git_sha` 필드는 비어 있고, `commit` 필드(4efe26a)와 `dirty_paths`에 기록돼 있다.

## 재현

```bash
cd ~/ws_coop_fix
# B
flock /tmp/cobot3-isaac-gpu.lock python3 tools/experiment/record_run.py run --output /tmp/coop_fix_runs \
  --experiment coop_transport_fix --condition "B ..." -- bash -c \
  'COOP_POSE_SOURCE=physics COOP_IK_HZ=120 COOP_PROFILE=ramp COOP_MERGE=1 COOP_DROP_GUARD_DZ=0.05 \
   python3 tools/integration/coop_direct_check.py --label B_new --out "$EXPERIMENT_RUN_DIR/artifacts"'
# A: COOP_POSE_SOURCE=usd COOP_IK_HZ=240 COOP_PROFILE=min_jerk COOP_MERGE=0 COOP_DROP_GUARD_DZ=0.05
python3 experiments/coop_transport_fix/plot_pitch.py
```

## 증거 위치 (호스트 로컬, 비공유)

`dbwlghks321-MS-7D77:/tmp/coop_fix_runs/coop_transport_fix/` (재부팅 시 삭제될 수 있음)

| 조건 | Run ID | 크기 | 종료 코드 |
|---|---|---|---|
| B | `run_20261214T155021674896Z_dbwlghks321-MS-7D77_coop_transport_fix_83c8f810` | 2.1 MiB | 1 |
| A | `run_20261214T155904980276Z_dbwlghks321-MS-7D77_coop_transport_fix_c47ffc06` | 2.0 MiB | 1 |

각 Run에는 `metadata.json`, `logs/`, `resources.csv`, `config/{worktree.diff, sim_config.yaml, coop_direct_check.py}`, `artifacts/{result.json, coop_trace.csv, isaac.log, coop_result.log, telemetry.json}`가 있다.

## 추가 실험 D1 / G1 / G2 (그립 강화 · 추종 대기)

공통: 같은 호스트(RTX 4060 Ti), 헤드리스 렌더 모드, robot1+robot2, lift_1_tray, 단일 실행(반복 NOT TESTED). G2는 대기열에서 빈 손 팔 속도 1.6배 설정이 함께 적용됨(운반 구간에는 영향 없음).

| 실행 | 변경 | 결과 |
|---|---|---|
| D1 | 들기 후 중단, 6초 유지 | 손 위치 오차 1.5 mm, 정지 시 피치 0.58° (숙임 없음) |
| G1 | 그리퍼 힘 상한 110, 예압 0.08 rad | 20.8 m에서 낙하. 구간 1 피치 +0.1°/9.3 m, 구간 2에서 대형 추종 지연 4.6 m |
| G2 | G1 + 추종 대기(15 cm) | 약 14 m 지점(구간 2 중반)에서 낙하 · 증거: /tmp/coop_fix_runs/coop_grip_diag/run_20261214T175415950994Z_dbwlghks321-MS-7D77_coop_grip_diag_a47c67b9 |

G2 상세: 구간 0~1(약 9.4 m)은 피치 ≤1.1°, 대형 추종 오차 ≤22 mm, 손가락 각 0.609/0.626 rad로 안정(B에서는 같은 구간 12~25° 숙임). 구간 2(옆걸음)에서 추종 오차가 15 cm 상한에 계속 붙어(75~96 s) 기준 궤적이 계속 멈춤, 실제 속도 약 0.23 m/s, 두 로봇 베이스 간격 오차 최대 -117 mm. 피치는 약 5 m 옆걸음 동안 0.4°→5.8°로 증가, 95.9 s에 한 번에 10.9°/z 0.584로 떨어져 낙하 가드 작동. 원인은 아직 미확정(NOT TESTED: 마지막 순간 접촉/충돌 여부, 옆걸음 시 두 로봇 상대 드리프트).

한계: 몸통 월드 위치는 시뮬레이터 정답(GT) 사용 — 실제 적용 시 오도메트리/AMCL 대체 필요(제안 3).

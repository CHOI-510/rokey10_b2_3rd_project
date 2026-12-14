# PR #36 협동 운반 종료·결과 전달 검증

## 목적과 환경

현재 실행의 최종 판정과 프로세스 종료 코드를 일치시키고, 실패 및 예외
경로에서 두 로봇의 바퀴 속도 목표를 0으로 내리는지 확인했다. 기준
main은 `f5ebecaf`, 기존 PR 참조는 `fb5b6c5`이다. 호스트는
`jeong-xps`, Python 3.12.3, NumPy 1.26.4, Bash 5.2.21이다. 시작·종료
UTC, SHA와 변경 상태, 명령, wall time은 각 Run의 `metadata.json`에
기록되어 있다. 기존 ROS 환경을 유지했고 ROS 노드, 빌드, DB는 사용하지 않았다.

| Run ID | 조건 | 결과 |
|---|---|---|
| `run_20261214T014920828380Z_jeong-xps_pr36_cpu_c8f79bdd` | CPU mock 최초 회귀 | 12개 통과, 묶음 종료 0 |
| `run_20261214T015040105983Z_jeong-xps_pr36_cpu_910a16eb` | 동일한 CPU 조건, 사례별 출력과 JSON 추가 보존 | 12개 통과, 묶음 종료 0 |
| `run_20261214T015007799202Z_jeong-xps_pr36_gpu_preflight_02c37fe0` | GPU·Isaac 실행기·Seg 가중치 확인 | 준비 검사 종료 1. `nvidia-smi -L` 종료 9, 기본 경로 실행기와 가중치 파일 미발견 |

CPU에서 주입한 PASS는 0, 인식 FAIL 판정과 잡힌 예외·정리 예외·실제 가중치
누락은 1, 잘못된 옵션 및 NaN은 2였다. 래퍼는 모의 실행기의 37을 그대로
전달했고, 현재 실행 ID와 맞지 않는 PASS를 받은 경우 1을 반환했다.
Leader 바퀴 명령 실패를 주입한 뒤에도 Follower 바퀴 0 명령을 시도하는
것을 mock 호출로 확인했다.

## 재현과 증거

저장소 루트에서 실행한다. 각 검증 명령의 종료 코드는 0이었다.

```bash
env PYTHONDONTWRITEBYTECODE=1 python3 isaacpjt/repair_shop/coop/test_execution.py -v
env PYTHONPYCACHEPREFIX=/tmp/pr36-evidence/pycache \
  python3 -m py_compile isaacpjt/repair_shop/coop/{coop_bumper_demo,seg_bridge,test_execution}.py
bash -n isaacpjt/repair_shop/coop/run_case.sh
git diff --check
```

원본은 이 호스트의 `/tmp/pr36-evidence/{pr36_cpu,pr36_gpu_preflight}/<run_id>/`에
있다. Run별 `logs/stdout-stderr.log`, `resources.csv`, `metadata.json`,
`summary.json`, `commands.sh`를 확인할 수 있다. CPU 재검증은 `config/`에
설정·diff·테스트 스냅샷을, `artifacts/`에 사례별 stdout/stderr와 JSON을
보존했다. 표의 세 실행과 해당 파일은 호스트 로컬 보존본이다.

기본 및 오프셋 배치의 Isaac 물리 검증은 **NOT TESTED**다. 두 배치의 실제
프로세스 종료 코드, PASS, 예상 밖 충돌 수, 수령대 지지, 양쪽 퇴각과 정지
측정은 N/A다. CPU 벽시계 측정과 mock 호출로 물리 동작을 판정하지 않았다.
[IsaacSim16 재현 명령과 확인 기준](../../isaacpjt/repair_shop/coop/README.md#isaacsim16-물리-재현)을 사용한다.

## 후속 검증 — 최종 접근 미도착 시 중단

기준 커밋은 `9dc83d1`, 확인한 main은 `dd8254e`다. CPU mock에서 최종
접근에 0.1 시뮬레이션 초를 부여하고 두 베이스의 미도착을 주입했다.

| Run ID | 결과 |
|---|---|
| `run_20261214T032343847405Z_jeong-xps_pr36_approach_1b530d74` | 가드 적용 전 파지 계획 호출을 재현. 신규 테스트 종료 1 |
| `run_20261214T032408499695Z_jeong-xps_pr36_approach_48df73e1` | 가드 적용 후 현재 실행 FAIL·종료 1, 파지 계획·그리퍼 닫기·들기 생략, 양쪽 0 속도 명령 확인. 전체 CPU 13개와 Python·Bash 구문 및 diff 검사 성공, 묶음 종료 0 |

원본은 호스트 로컬 `/tmp/pr36-approach/pr36_approach/<run_id>/`의 로그,
메타데이터 및 설정·diff 스냅샷에 있다. CPU 재현은 기존 명령을 사용한다.
IsaacSim16 실패 정지 재현은 기본 배치 명령에
`--final-approach-seconds 0.1`을 추가한다. 종료 1,
`reason=final_approach_not_arrived`, `approach.arrived=false`,
빈 `grasp_plan` 및 `lift_metrics`, 양쪽 `wheel_zero_targets_sent=true`를
확인한다. 실제 GPU 정상·오프셋·실패 정지와 물리 정지 관측은 NOT TESTED다.

## 후속 검증 — 실제 GPU 물리 검증 (정상 · 오프셋 · 최종 접근 실패 및 이동 중 실제 정지)

에셋(`repair_equipment/asset/Front_Bumper.usd` 자동 탐색, `best.pt`, `seg13` Python)이
준비된 데스크탑 호스트(`dbwlghks321-MS-7D77`, RTX 4060 Ti 8 GB, Isaac Sim 5.1 headless,
공유 GPU 락 `/tmp/cobot3-isaac-gpu.lock`, `tools/experiment/record_run.py`)에서
실제 PhysX 물리 + 손목 D455 RGB-D + CPU `yolo26s-seg`로 전 항목을 검증했다.
검증 과정에서 발견된 2건의 실제 회귀를 수정하고 동일 최종 커밋(`fb24b89`, `dirty=false`)에서
정상·오프셋·실패/정지 3개 케이스를 모두 재확인했다.

### 수정 전 실패 비교군 및 원인

| Run ID | Git SHA | 케이스 | 종료 코드 | 판정 · 원인 및 수정 |
|---|---|---|---|---|
| `run_20261214T042313395939Z_dbwlghks321-MS-7D77_pr36_default_8f014b8d` | `5d4aab2` | 정상 | `124` | 물리 운반·안착(`45.6 mm / 0.46°`, 충돌 `0/0`)과 `simulation_app.close()`·`result.json` 기록(`wall=222 s`)은 끝났으나, `sys.exit()`의 `Py_Finalize()` 단계에서 Isaac Sim 5.1 잔여 스레드 행으로 `timeout 360` 초과 → `0666250`에서 `perception_grasp.py`와 동일하게 `main()`·flush 직후 실제 Isaac 실행 시 `os._exit(exit_code)` 적용 |
| `run_20261214T043458381585Z_dbwlghks321-MS-7D77_pr36_offset_7b34af9c` | `0666250` | 오프셋 | `1` | 오프셋 인식 오차 `23.7 mm` 시 날개 35 mm 진입이 얇은 끝단에 걸려 `L_stall=0.6185 rad`가 공용 상한 `0.6200 rad`에 막혀 예압 부족으로 운반 중 이탈 |
| `run_20261214T044009674965Z_dbwlghks321-MS-7D77_pr36_offset_7aa83a6f` | `bc5787c` | 오프셋 | `1` | 상한만 `0.642 rad`로 상향하자 들기(`+17.9 cm`)는 통과했으나 얇은 끝단 과압착(`0.639 rad`)으로 후퇴 중 이탈 → `fb24b89`에서 `dual_grasp_planner.py` 날개 진입 깊이를 `35 mm → 42 mm`로 깊게 두고 과압착 방지 상한 `0.620 rad` 유지 |

### 최종 커밋 `fb24b89` GPU 물리 검증 결과 (단일 SHA · `dirty=false`)

| 케이스 | Run ID | 종료 코드 | 판정 (`reason`) | Seg+ICP 오차 | 운반 · 안착 (XY / Yaw / 드리프트) | 수령대 지지 · 양쪽 퇴각 · 충돌(L/F) | 양쪽 0 명령 |
|---|---|---|---|---|---|---|---|
| **정상 (default)** | `run_20261214T045139792664Z_dbwlghks321-MS-7D77_pr36_default_3e6937aa` | `0` | **PASS** (`ok`) | `10.63 mm / 0.46°` | `5.61 m`, 최대 롤 `0.67°` / **`26.07 mm / 0.66° / 0.0 mm`** | `true` · `true` · **`0 / 0`** | `true / true` |
| **오프셋 (offset)** | `run_20261214T044532110452Z_dbwlghks321-MS-7D77_pr36_offset_c26e8f6d` | `0` | **PASS** (`ok`) | `12.26 mm / 0.68°` | `5.50 m`, 최대 롤 `0.46°` / **`41.55 mm / 1.05° / 0.0 mm`** | `true` · `true` · **`0 / 0`** | `true / true` |
| **최종 접근 실패 + 정지** (`--final-approach-seconds 0.1`) | `run_20261214T045010195266Z_dbwlghks321-MS-7D77_pr36_approach_fail_stop_03d9e095` | `1` | **FAIL** (`final_approach_not_arrived`) | `10.93 mm / 0.53°` | `approach.arrived=false`, `grasp_plan={}`, `lift_metrics={}` (파지 완전 차단) | N/A · N/A · **`0 / 0`** | `true / true` |

*(참고: `0666250` 정상 실행 `run_20261214T043012233127Z_dbwlghks321-MS-7D77_pr36_default_491c1518`도 종료 코드 `0` · PASS, 안착 `42.48 mm / 0.41°`, 충돌 `0/0`을 확인했다.)*

### 이동 중 실패 시 양쪽 베이스 실제 정지 실측 (`03d9e095`, `sim_s = 6.9000 ~ 7.4417 s`)

`--final-approach-seconds 0.1` 실패 직전 주행 구간(`6.9000 → 6.9917 s`)과 바퀴 0 명령 직후 `0.45 s` (`54` 스텝, `120 Hz` 물리 스텝) 연속 베이스 위치 실측 결과다. 전체 57행 시계열은 [stop_trace_fb24b89_03d9e095.csv](stop_trace_fb24b89_03d9e095.csv), 3개 최종 런의 요약 JSON은 [gpu_validation_fb24b89_summary.json](gpu_validation_fb24b89_summary.json)에 보존했다.

| 로봇 | 0 명령 직전 실측 주행 속도 (`6.900→6.992 s`) | 0 명령 시점 위치 (`6.992 s`, m) | `0.45 s` 후 위치 (`7.442 s`, m) | 총 제동 밀림 (mm) | 최종 `0.10 s` 잔여 선속도 (m/s) | 최종 `0.10 s` 잔여 각속도 (°/s) |
|---|---|---|---|---|---|---|
| **Leader (`robot1`)** | `0.433 m/s` | `(-14.90784, -6.79595)` | `(-14.91314, -6.77693)` | `19.75 mm` | **`0.00663 m/s`** | **`0.131 °/s`** |
| **Follower (`robot2`)** | `0.378 m/s` | `(-13.52327, -6.81183)` | `(-13.52427, -6.79599)` | `15.88 mm` | **`0.00564 m/s`** | **`0.094 °/s`** |

- **원본 저장 위치 (호스트 로컬, 비공유)**: `dbwlghks321-MS-7D77`의 `/tmp/pr36-validation-5d4aab2/` (`1.7 MiB`), `/tmp/pr36-validation-0666250/` (`3.3 MiB`), `/tmp/pr36-validation-fb24b89/` (`4.3 MiB`)에 각 Run별 `metadata.json`, `logs/stdout-stderr.log`, `resources.csv`, `artifacts/{result.json,trace.csv,stdout.log,stderr.log}`가 보존되어 있다.
- **CPU 회귀 재확인 (`fb24b89`)**: `test_execution.py` 15/15 PASS, `pytest` 7/7 PASS, `py_compile` / `bash -n` / `git diff --check` 모두 종료 0.
- **미측정 항목**: ROS 2 Nav2/MoveIt 외부 노드 연동 및 손목 6축 F/T 센서 토픽은 `NOT TESTED`(단독 Isaac Sim 5.1 PhysX + 내부 메카넘/Lula IK 검증 범위).

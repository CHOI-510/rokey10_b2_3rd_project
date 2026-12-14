# PR #35 단일 파지 회귀 검증

## 기준과 환경

- IsaacSim16의 `fix/pr-35` HEAD와 원격 PR #35는 `e53f57370289186b6cfdbb326ff85deacae974bf`. 원격 main은 `f5ebecaf6837577ba3c95032d1f00b52620db7fe`. 초기 작업 트리에 미커밋 변경이나 추가 로컬 커밋이 없었다. main 기본 이동 백엔드는 `reservations`.
- Isaac Sim `5.1.0-rc.19+release.26219.9c81211b.gl`, Isaac Python 3.11.13, PyYAML 6.0.2, NumPy 1.26.4. RTX 5080 Laptop, 16303 MiB. 사전 점검에서 유휴 시 449 MiB 사용, 15392 MiB 가용, 0%. 최초 A 실행은 주행 Isaac PID 24125가 GPU를 점유해 exit 75로 차단됐다. 이후 해당 PID가 사라진 시점에 독립 실행했다.
- 대상 프로세스에만 ROS_DOMAIN_ID=138 지정. 호스트 셸의 기본 도메인은 136, ROS_HOME 미설정으로 상속. 기존 `$FASTRTPS_DEFAULT_PROFILES_FILE`과 Fast DDS RMW 유지. XML은 127.0.0.1 및 10.10.0.1~5 유선 UDP whitelist다. Kit에 Bridge 비활성 인자를 전달했고 A/B/C 시작 로그에서 USD ROS2 OmniGraph 비활성화를 확인했다. DDS 참여자 통신 실험은 NOT TESTED.
- 작성자의 PR 본문과 README를 확인했다. 원본 실험 로그/CSV/GIF는 PR에서 제외됐고 검색한 로컬 경로에서도 확보하지 못했다. 작성자 보고는 스패너 3/3, 소켓렌치 4/4, 드릴 안착과 간헐적인 inner_knuckle 1~3 tick, 0.033 N·s다. 드릴의 반복 횟수는 공개 문서에 없다.

## 비교 조건

| 조건 | 트레이·작업대 | 패드 및 조인트 | 공구 설정 |
|---|---|---|---|
| A main 기존 README | 베이스, flat 0.10 m | 고무 표면, 추가 캡 없음, 생성한 공식 USD의 mimic 사용 | 스패너 25 N 명시. 소켓렌치와 드릴은 main README에 재현 명령이 없어 같은 작업대·트레이에 품목 기본 파지 설정 적용 예정 |
| B PR에 A와 동일한 CLI | 베이스, flat 0.10 m, 받침대 0 m | 기본 YAML로 테이퍼 2→5 mm, mimic 감쇠비 0.7. 주파수는 USD 2500 Hz | 스패너 CLI의 25 N 우선. 드릴에 35~65 N 및 40000 N/m·200 N·s/m 유연 접촉 |
| C PR README | 베이스, flat 0.80 m, 받침대 +0.25 m | 같은 테이퍼·감쇠비. 원본 명령은 25000 Hz. 최종 재현 명령은 스패너만 2500 Hz | 스패너 30 N, 소켓렌치 45 N, 드릴 35~65 N. 시작 홈, 관측 30°·0.42 m·관절 이동, 빈손 1.5 rad/s |

인자 생략 시 A/B 모두 바닥 트레이이며, B의 스패너/소켓렌치에는 30/45 N과 plane-aware가 적용된다. 이번 A/B는 main이 성공했다고 보고한 베이스 트레이 명령을 회귀 기준으로 삼는다. CLI 및 YAML 변화는 확인했다. 물리 비교는 실행별 결과를 기준으로 판단한다.

## CPU 및 통합

- Python 컴파일, baseline/PR 래퍼 `bash -n`, 두 YAML 파싱 및 모든 `args` 키 검사, 3품목 CLI 파싱/우선순위, `git diff --check` 통과. GJK 합성 큐브 겹침·접촉·0.5 m 이격 3/3 통과. 저장소의 단일 파지 전용 단위 테스트는 확인되지 않았다. 앞선 CPU 하네스 시도 두 건은 필수 인자/AST 로딩 오류로 실패했고 로그를 보존했다.
- 원본에서 공식 게인 USD와 전방 USD를 별도 생성했다. 도구가 원본 해시 및 한정된 변경 범위를 검증했다. 전방 이동 31개 강체, 받침대 활성화 시 30개 강체 상향. USD 카메라와 USD optical frame 오차 0.00 mm 및 0.00°.
- 로컬 URDF와 원본 USD의 장착 translation 일치. 전방 USD의 `mid_mount_joint`는 (0.25, 0, 0.06) m, 로컬 URDF는 (0, 0, 0.06) m. C에서 `ur_base_joint`는 (0, 0, 0.25) m, 로컬 URDF는 (0, 0, 0) m. D455 mount xyz (-0.095, 0, 0.038) m, optical xyz (0, 0, 0.015) m 일치. MoveIt 연동은 해당 장착 TF와 받침대·패드 충돌 모델을 프로파일에 맞춰 검증해야 한다.
- [PR #36](https://github.com/CHOI-510/rokey10_b2_3rd_project/pull/36) head `9dc83d19`의 diff는 두 로봇을 동일 전방 USD에서 배치하는 코드, 동일 +0.25 m 받침대와 3 mm 간극, 거싯 convexHull, 2→5 mm 패드, 25000 Hz/0.7을 사용한다. #36 범퍼는 강체 비틀림 접촉(k=0)과 픽업·수령 안장, #35 드릴은 유연 접촉과 베이스 트레이를 사용한다. 합성한 두 로봇 USD 및 실제 접촉은 NOT TESTED.

## 재현

```bash
export ISAAC=/home/rokey/isaacsim ROS_DOMAIN_ID=138
E=$(mktemp -d /tmp/pr35-validation.XXXXXXXX)
S=experiments/pr35_grasp
python3 tools/experiment/record_run.py run --output "$E" --experiment pr35_cpu --issue 35 -- python3 "$S/cpu.py" "$E"
python3 tools/experiment/record_run.py run --output "$E" --experiment pr35_usd --issue 35 -- bash "$S/usd.sh" "$E"
mkdir "$E/main"
git archive f5ebecaf isaacpjt/repair_shop repair_equipment/asset | tar -x -C "$E/main"
bash "$S/run_matrix.sh" "$E" A spanner
bash "$S/run_matrix.sh" "$E" B spanner
bash "$S/run_matrix.sh" "$E" C spanner
```

C는 스패너 3회, 소켓렌치 4회 재현을 목표로 한다. 이번에는 수정 C 스패너 1회까지 확인했다. 드릴은 첫 1회부터 시작하고 접촉이 간헐적이므로 반복한다. 소켓렌치·드릴 원본 USD 및 참조 에셋이 들어 있는 폴더를 `COBOT3_SEG13_ASSET`으로 지정한 뒤 `run_matrix.sh`에 `socket_wrench` 또는 `drill`을 넘긴다. 겹쳐 실행하지 않는다. GPU가 점유 중이면 스크립트가 종료한다.

판정은 `artifacts/result.json`과 원본 로그를 사용한다. 오브젝트의 트레이 바닥 접촉은 감사 로그에서 `place_tray/plate` 상대 경로를 대조한다. `base_place_judge.item_tray_contacts_verify`는 트레이 전체 집계다. 안착 footprint, `hold_2s_move_mm`(시뮬레이션 마지막 2초 위치 표본의 초기 표본 대비 최대 3D 변위), `tilt_vs_rest_deg`, `collision_audit_unexpected_n`, 감사 로그의 `inner_knuckle` 상대 콜라이더·단계·접촉량을 확인한다.

## 이번 실행 결과

| 조건 | 스패너 성공/실패 | 소켓렌치 성공/실패 | 드릴 성공/실패 |
|---|---|---|---|
| A | 1/0 · PASS | 0/0 · NOT TESTED | 0/0 · NOT TESTED |
| B | 1/0 · PASS | 0/0 · NOT TESTED | 0/0 · NOT TESTED |
| C 원본 | 0/1 · 시작 충돌 | 0/0 · NOT TESTED | 0/0 · NOT TESTED |
| C 수정 최종 | 1/0 · PASS | 0/0 · NOT TESTED | 0/0 · NOT TESTED |
| C 중간 진단 | 0/5 | 0/0 · NOT TESTED | 0/0 · NOT TESTED |

- A 스패너 `run_20261214T021413297000Z_IsaacSim16_pr35_A_spanner_b2f21433`. 시뮬레이션 57.33 s, 애플리케이션 벽시계 248.6 s, 기록 래퍼 259.287 s. 트레이 바닥 plate 접촉 1008 이벤트(안착 검증 단계의 tactile callback 집계), 최대 법선 충격량 0.00424 N·s. 풋프린트 여유 x/y 112.1/65.9 mm, 안착 성공, 2초 변위 0.02 mm, 기울기 1.77°, 예상 밖 접촉 0건(감사 집계). `physics_metrics.json`에 판정과 plate 쌍 상세를 보존했다.
- A 사전 점유 차단 `run_20261214T021020866270Z_IsaacSim16_pr35_A_spanner_b0e79502`. B 사전 점유 차단 `run_20261214T022006234099Z_IsaacSim16_pr35_B_spanner_590c0d6c`. 이때 PID 27463의 `run_sim.py`는 주행 작업 트리에서 실행 중이었다. 해당 PID 종료 뒤 B를 재실행했다.
- B 스패너 `run_20261214T022216916808Z_IsaacSim16_pr35_B_spanner_56a6577a`. 시뮬레이션 57.23 s, 애플리케이션 벽시계 205.6 s. plate 접촉 1008 이벤트, 최대 법선 충격량 0.00428 N·s. 안착 성공, 2초 변위 0.06 mm, 기울기 1.77°, 예상 밖 접촉 0건. 같은 CLI에서 스패너 기본 파지 회귀가 재현되지 않았다.
- CPU 성공 `run_20261214T021205823944Z_IsaacSim16_pr35_cpu_76dbdcb6`, USD 복사본 `run_20261214T020930126000Z_IsaacSim16_pr35_usd_2dda3994`, 오프셋 `run_20261214T021230761902Z_IsaacSim16_pr35_offsets_7ca4fa33`.
- 원본 로그, A 결과 JSON과 렌더 산출물, USD 복사본과 캐시는 IsaacSim16 로컬 `/tmp/pr35-validation.tu8zGpuL`(약 330 MiB)에 있다. 이 호스트에서 실행 계정으로 접근하며, 팀 공유 위치는 확인되지 않았다. 경량 메타데이터/구성 및 측정값은 이 보고서 옆에 보존했다. A 메타데이터의 Git SHA는 기록 도구 실행 위치인 PR 트리 기준이다. 실제 A의 실행 소스는 명령·조건에 기록된 f5ebecaf 아카이브다.
- 수정 C의 추가 스패너 반복과 seg13 원본 에셋 확보 후 소켓렌치·드릴 물리 검증이 남았다. A/B에서 기본 스패너의 안착 회귀가 확인되지 않아 공용 YAML 기본값 분리를 적용하지 않았다. GitHub API의 기계적 병합 상태는 clean이며 물리 회귀 검증 기준에서는 병합 보류다.

## 확인된 호환성 문제와 0.80 m 진단

- 기존 `--pad-model usd`에 PR의 YAML 테이퍼가 상속돼 초기화가 중단됐다. 명시한 USD 패드가 상속된 고무 캡보다 우선하도록 수정했다. 직접 요청한 캡에 대한 기존 호환성 검사는 유지했다. CPU 재현 FAIL `af379ec0`, 수정 후 PASS `61d5fb21`, 홈 옵션 포함 CPU PASS `1d65d809`.
- 원본 README 명령 `c5590dba`는 `world.reset()`의 첫 물리 스텝에서 상완·전완과 상판 접촉으로 중단됐다. 구문상 홈 설정은 이후 settle에서 실행될 예정이었다. 첫 스텝 전 세션 조인트 상태를 적용한 0° 홈 `d541d95f`에서는 손가락/패드와 상판이 겹쳤고, −90° 홈 `78abcb1b`에서는 상완과 상판이 접촉했다. 180° 홈 진단 `55024cd0`은 시작 접촉 없이 그리퍼 준비까지 진입했으며 관측 경로에서 차단됐다. 원본과 각 후보의 접촉 쌍과 최소 분리 거리는 실행별 JSON에 있다.
- 시뮬레이션 물리 cadence 240 Hz, 렌더 루프 60 Hz 설정이다. 안착 변위는 verify 루프에서 수집한 시뮬레이션 시계의 마지막 약 2초 위치 표본에서 계산했다. 원본 trace/force CSV와 스냅샷은 로컬 run의 `artifacts/`에서 확인한다. [비교 CSV](physics_comparison.csv)와 [그래프](physics_comparison.png)는 `python3 experiments/pr35_grasp/summarize.py "$E" experiments/pr35_grasp`로 재생성할 수 있다.

- 180° 홈 및 IK 시드 복사 수정 `run_20261214T023749745746Z_IsaacSim16_pr35_C_spanner_2b3ea989`에서 초기화, 관측·인식, 집기, 회전 운반까지 성공했다. 하강(`lower`)에서 예상 밖 접촉 없이 낙하했다. 양 패드 법선력이 약 30 N에서 마지막 tick 0 N으로 떨어졌고, 하강 79개 표본에서 양쪽 접촉률은 각각 87.3%였다. 물체의 TCP 대비 최대 회전 16.37°, 하강 중 최대 상대 이동 122.6 mm, 낙하 판정 시 물체–TCP 거리 162.8 mm. 기존 C carry 높이는 0.90 m, 트레이 위 배치 TCP 목표는 0.3728 m였다. 비교용 B의 높이는 각각 0.6189 m와 0.3730 m, 하강 112개 표본에서 양쪽 접촉률 100%였다.

- 하강 0.12 m/s 단일 변경 `run_20261214T024250838795Z_IsaacSim16_pr35_C_spanner_05ff6388`도 낙하했다. 하강 225 표본, 양 패드 접촉률 95.6%, 마지막 법선력 0 N, TCP 가속도 p95는 0.69→0.59 m/s²였다. 감속을 최종 실행 명령에서 제외했다.
- **수정 C 스패너 PASS** `run_20261214T024836013567Z_IsaacSim16_pr35_C_spanner_5346dbd5`. B의 성공 조건과 동일하게 mimic 2500 Hz만 적용해 하강·트레이 안착·퇴각·홈 복귀를 완료했다. 시뮬레이션 45.35 s, 애플리케이션 벽시계 268.5 s, 트레이 바닥 plate 접촉 확인, 2초 변위 0.15 mm, 기울기 1.78°, 예상 밖 접촉 0건. 이번 샘플에서 2500 Hz의 효과를 확인했다. 소켓렌치·드릴 물리 검증과 주파수 비교는 NOT TESTED이며 품목 기본을 유지했다.
- 소켓렌치·드릴의 트레이 바닥 접촉, 정상 안착, 2초 변위, 기울기, 예상 밖 접촉 및 드릴 `inner_knuckle` 수치는 미측정(null)이다. 0.80 m 스패너 진단에서 나타난 knuckle–작업대 접촉은 드릴 스침의 증거와 별개다.

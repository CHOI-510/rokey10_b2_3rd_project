# A01 재개 및 통합 검증

A01 `6fdbeda`에서 재개했다. 검증은 ROS Jazzy CPU/Fake, Docker network none 또는 네이티브 localhost, 임시 SQLite에서 수행했다.

## Phase C 재전송

기존 실패 `run_20261213T002244552791Z_jeong_issue_026_a01_882e90fb`에서 종료된 원장의 wire ID가 RMF fleet adapter까지 도달했다. 보존 로그의 시각은 ROS 로그 벽시계 초다.

| 사건 | 타임스탬프 (s) |
|---|---:|
| 재전송 큐 등록 | 1797121545.327494866 |
| 동일 booking 재실행 시작 | 1797121546.243328486 |
| 관제가 릴레이에서 재실행 감지 | 1797121546.245521708 |
| RMF 취소 | 1797121546.248711692 |

기존 테스트는 adapter의 `REFUSED` 문구만 40초 기다렸다. 관제의 선행 취소도 재전송을 정지시킬 수 있어 이 조건에서 timeout이 발생했다. 패치는 이전 실행보다 새로운 시작 시각을 가진 취소 업데이트를 확인한다. 같은 ID에는 관제의 재실행 감지 또는 adapter의 거절을 허용한다. 처음 보는 ID에는 adapter의 `REFUSED`를 요구한다. 두 경우 모두 새 MoveTo UUID, adapter NAVIGATE 증가, SQLite 원장 변경이 없어야 하고 정상 후속 소환이 완료되어야 한다. Fake ROS 재기동 뒤 관제가 주행과 팔 서버를 발견할 때까지 기다린다. 패치는 외부 `repair_rmf`의 고정 리비전 복사본에 적용하며 운영 adapter와 관제의 취소 정책을 유지한다.

## 계약과 통합 판정

| 후보 | 결과 |
|---|---|
| A02 `5edef31` 및 인계 tip `b5cb25b` | A01은 `zones`를 구역→소유자 객체로 게시한다. `f04d7ec` handler는 구역 이름을 추출하고 ACK한다. A02 커밋 handler는 문자열 배열을 요구해 실제 A01 payload를 거절했다. mock lane 호출과 ACK가 0건인 것을 확인했다. `f04d7ec`과 A02 병합 시 adapter 및 문서 충돌을 확인했다. A02 strict traffic과 소유권·lane 잠금 결합은 보류했다. |
| A03 `577877f`, 인계 `c1118a2` | 별도 `IdempotentWorkRequest` 서비스와 CLI, 접수·작업·재고의 원자적 커밋, 장비 잠금의 DB 삭제 커밋 후 메모리 해제를 `de7d3ec`에 선택 이식했다. 기존 `WorkRequest.srv`와 `Summon.srv`는 기준과 바이트가 같다. A03 전체 병합은 Fake executor, RMF backend 및 원장 테스트가 충돌했다. 이 경로는 기존 A01 D10 배정 가드 및 D7/D11 복구 구현을 유지했다. |
| R2 원본 `f552db7` | 기존 `WorkRequest`와 `Summon`에 `request_id` 및 `replayed`를 추가하는 별도 배포 계약이다. A03 endpoint와 호환되지 않는다. R2의 `intake_requests`와 A03의 `work_requests`가 모두 v5를 사용해 A01을 v6으로 올렸다. R2 v5 파일 이관 뒤 두 테이블의 존재와 새 접수 쓰기를 확인했다. 두 접수 원장 사이의 응답 재사용은 제공하지 않는다. |
| 기존 D10, D7/D11 | `3c3103f` 및 앞선 커밋에 통합되어 있다. A03 소스의 중복 구현을 추가로 가져오지 않았다. |
| nav, sensor, lift, gripper 및 main 전체 | 기존 Git 정리 분류를 유지했다. 이번 Phase C 계약 확인과 독립적인 후보는 병합하지 않았다. |

A03의 중복 요청 키는 단일 관제 DB 범위다. GUI·웹은 기존 접수 경로를 사용한다. R2의 기존 endpoint 교체 및 Summon 접수 멱등성은 이번 로컬 통합 범위 밖이다.

## 재현 및 증거

```bash
rmf=/path/to/repair_rmf
out=$(mktemp -d /tmp/a01-repro.XXXXXXXX)
python3 tools/phase_c/check_zone_contract.py "$rmf"
bash tools/phase_c/verify.sh "$rmf" "$out/phase-c"
bash tools/d10_compat/verify.sh "$out/d10"
python3 tools/d10_compat/check_sqlite.py "$out/d10"
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=165 ROS_HOME="$out/ros" ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
colcon --log-base "$out/log" build --base-paths "$PWD" --build-base "$out/build" \
  --install-base "$out/install" --packages-up-to repair_bringup
source "$out/install/setup.bash"
REPAIR_SMOKE_DIR="$out/smoke" bash test.sh --smoke
```

접수 재시작 검증에서는 시험용 DB를 지정하여 `ros2 launch repair_bringup fake_all.launch.py gui:=false reset_db:=false db_path:=...`를 실행한다. `ros2 run repair_control cli request part_A --request-id a01-admission-1`을 반복하고 다른 품목과 같은 ID의 거절을 확인한다. 같은 DB로 관제를 다시 띄워 응답을 비교한다.

실행별 명령, 종료 코드, 벽시계 구간, 조건 및 diff는 [실험 기록](../experiments/issue_026_a01_resume/)과 이 호스트의 `/home/eunjeong/rmf_sprint_A/handoffs/A01-resume.sOzgMIbu/runs/`에 있다. 원본 Phase C·D10·FSM 로그와 SQLite 파일은 같은 로컬 인계 디렉터리의 실행별 출력 폴더에 있다. 읽으려면 실행 호스트에서 접근하거나 디렉터리를 복사한다. 외부 공유 저장소에는 올리지 않았다.

시뮬레이션 시간, 실물/TCP 구동, Isaac/GPU, 실측 nav graph·zone↔lane, 센서와 스크린샷은 NOT TESTED 또는 N/A다. 자세는 Fake AMCL 콜백에서 m 단위로 관측했으며 주기별 원본 측정은 수집하지 않았다.

### 원인 재현 대조

| 실행 ID 끝자리 | 조건 및 결과 |
|---|---|
| `bf097355` | 비계측 원본 restart 단독 실행에서 adapter가 먼저 거절했다. 기존 `REFUSED` 조건도 통과해 timeout이 순서에 따라 발생함을 확인했다. |
| `277a7beb` | 닫힌 wire ID의 adapter 콜백만 0.5초 지연한 원본 verifier. 관제 재실행 감지와 RMF 취소가 발생했다. |
| `14c322f7` | 동일한 0.5초 지연에서 수정 verifier가 관제 선행 취소와 외부 ID 거절을 확인했고, 정상 후속 소환이 완료됐다. |
| `11fadfd3` | 지연 없는 restart 단독 실행에서 두 ID의 취소, 후속 소환, lane 잠금과 재개, Core 재기동 격리와 수동 해제 통과. |
| `7ec5422f` | 다중 로봇 단독 실행에서 2대 순차 도착, 직접 전송 거절, E-stop 및 재개 통과. |

[이벤트 CSV](../experiments/issue_026_a01_resume/phase-c-replay-events.csv)는 각 로그의 한 실행당 관측 이벤트다. [지연 계측 패치](../experiments/issue_026_a01_resume/test-delay.patch)는 A02 저장소가 아닌 임시 f04d7ec 복사본에만 적용했다. 패치 적용 명령은 `git -C <복사본> apply --unidiff-zero <패치>`다. 원래 adapter의 시간 특성을 바꾼 대조군이라 생산 지연 측정에 사용하지 않는다.

Jazzy CPU 161건과 FSM Fake T001 정비, 비ROS mock 158건(생성 서비스 테스트 모듈 1개 SKIP), D7/D11 QA 13건, D10 dispatcher 11개 시나리오 및 SQLite 11건이 통과했다. 같은 D10 Fake 시나리오별 단일 관측 시간은 [비교 그래프](../experiments/issue_026_a01_resume/d10-terminal-wall.png)와 [재생성 코드](../experiments/issue_026_a01_resume/plot_d10.py)에 있다. 시작부터 terminal 샘플까지 벽시계 초로 비교했으며, 운영 현장의 시간 분포는 측정하지 않았다.

### 세션 중 추가된 A02·A03 커밋

- A02 `9a343a5`는 구역→소유자 객체를 허용하고 이전 adapter 세션의 열린 요청을 실행 대상에서 제외한다. 이 변경을 포함한 `6ab726f`의 실제 소유권 SQL을 A01 v6 원장에 적용했다. 이전 세션의 열린 wire, 로봇 불일치, 원장 밖 ID는 거절했고 현재 세션의 정상 예약은 허용했다. 실행 `3ef4768e`. `f04d7ec`과의 병합에는 adapter, launch, 소유권 모듈과 테스트 등 충돌이 남아 있으므로 A02 전체 이력의 병합은 보류했다.
- A03 `50781f7`은 검증 도구·문서·증거를 추가했고 접수 구현은 `577877f` 그대로다. A03 팀의 `a03-replay.zGpTaeew`에는 외부 adapter `65098e4`에서 Core 재시작 뒤 열린 wire의 추가 MoveTo 수락 1회가 기록되어 있다. 이번 Phase C 수정은 이미 종료된 ID 및 처음 보는 ID의 검증 조건에 적용된다. 현재 세션에서 열린 wire를 다른 본문으로 복제하는 경우는 이번 A01 실행에서 검증하지 않았다.

A02 `6ab726f`와 A01 v6의 Fake 교차 실행 `81c7eb8a`도 통과했다. 관제와 Core 재기동 후 고아 Action은 CANCELED였고 22초 동안 새 MoveTo는 0건이었다. 복원된 구역 잠금은 lane 1 ACK를 받았다. 테스트용 수동 해제 뒤 정상 이동이 완료됐으며 종료 ID와 외부 ID가 관제 없이도 차단됐다.

최종 `c700c3c4`에서 고정 `f04d7ec`와 A01의 12개 패키지 빌드, FSM/RMF 소환·정지·재개, 재전송과 구역 잠금, 관제/Core 재기동 및 다중 로봇 전체가 통과했다. `277a7beb`는 기대한 `TimeoutError: refused`로 종료했고, 같은 지연을 사용한 수정 대조 `14c322f7`은 재기동 검증을 끝까지 통과했다.

검증 원본의 로컬 인계 디렉터리는 이 보고서 작성 시 262773040 bytes였다.

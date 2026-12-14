# L3 Equipment Executor 인계

기준은 `origin/feat-26-rmf-l23`의 `4bd9bc195262c7e99df352f561a054017c4489a4`다. 작업 브랜치는 `agent/l23-d10-fake-executor`다.

- `repair_control/repair_control/fake_equipment_executor.py`는 작업 등록, RMF Compose 요청, booking 소유권 검사, 장비 실행과 종결을 담당한다.
- `repair_control/repair_control/equipment.py`는 기존 명령의 종결을 받을 수 있도록 선택적 콜백을 제공한다.
- `tools/d10/verify.sh`는 독립 Fake fleet에 실제 RMF dispatcher를 연결한다. 장비 구동, 로봇 이동, 팔 제어 클라이언트를 만들지 않는다.
- `repair_control/test/test_fake_equipment_executor.py`는 수락 전 실행, 소유권 불일치, 장비 인터락, 장비 응답 없는 RMF 완료, RMF 종결 누락, 수락 전 취소 경계를 검증한다.

## 재현

```bash
run=$(mktemp -d /tmp/d10-repro.XXXXXXXX)
ROS_DOMAIN_ID=183 PYTHONDONTWRITEBYTECODE=1 \
  PYTEST_ADDOPTS="-o cache_dir=$run/pytest-cache --basetemp=$run/pytest-tmp" bash test.sh
bash tools/d10/verify.sh "$run/live"
```

E2E에는 로컬 `repair-rmf:jazzy` 이미지와 호스트의 순수 Python `websockets` 패키지 디렉터리가 필요하다. 경로는 `D10_WEBSOCKETS_MODULE`로 지정할 수 있다. Docker는 `--network none`으로 실행하고 컨테이너 안에서 DDS 도메인 183 및 localhost 발견만 사용한다. 실행 시 만든 스케줄러와 dispatcher만 종료한다. 테스트 DB와 출력은 새 출력 디렉터리에 남는다.

## 후속 통합

일반 관제 `WorkRequest` 및 외부 `repair_rmf` 본체 adapter의 Custom Action 연결은 남아 있다. 본체 연결은 그 저장소에서 Compose 고려 정책 및 action callback을 활성화하고, 현재 booking과 소유권을 검증한 뒤 관제의 장비 인터락으로 전달해야 한다. 운영 관제의 일반 정비 요청에는 재고 차감, 로봇 배정 및 기존 단계의 전환 규칙을 함께 설계해야 한다.

D12는 별도 계약으로 제안한다. `WorkRequest` 및 `Summon` 요청에 호출자가 재시도 때 보존하는 `request_id`를 추가하고, 관제는 호출자 범위·ID·요청 내용의 해시·첫 응답을 영속화한다. 같은 ID와 내용이면 첫 응답을 반환하고 내용이 다르면 거절한다. 이번 D10의 내부 토큰은 booking 실행 소유권 확인에만 쓰인다.

측정 자료, 실행 ID 및 미검증 항목은 [REPORT.md](../REPORT.md)를 참조한다.

## FSM/RMF 공존 후속 검증

후속 브랜치는 `agent/l23-d10-fsm-compat`이며 기준은 `2c6c5fe8e7dc26b528832b9836157f698d6461da`다. [후속 보고서](../D10_FSM_COMPAT_REPORT.md)에 재현 명령, 실행 ID, 원본 위치 및 판정이 있다.

다른 로봇 ID로 장비 실행 및 SQLite 기록이 가능한 경계 결함을 재현했다. D10의 실행 중 Offline 전이와 관제 백엔드의 무중단 전환에는 현재 검증할 수 있는 본체 경로가 없다. 런타임 변경 요청이 성공하더라도 기존 RMF 객체는 유지되며, 재시작 시 미완료 작업은 기존 정책으로 취소된다. 이 브랜치는 테스트 및 관측 자료를 제공한다.

최종 라이브 검증은 `run_20261212T163930089570Z_jeong_d10_fsm_compat_104f6490`이다. [실패 재현 JSON](../experiments/issue_026_rmf_backend/run_20261212T163930089570Z_jeong_d10_fsm_compat_104f6490/failure_reproduction.json)에서 실제 배정과 전달 로봇, SQLite 결과, 파라미터 및 재시작 관측을 확인할 수 있다.

## D10 Booking 로봇 가드

작업 브랜치는 `agent/l23-d10-robot-identity-guard`다. 가드는 RMF 상태의 fleet·로봇·진행 상태 및 해당 명령의 실행 허용 목록을 장비 명령 직전에 검증한다. [경계 검증 보고서](../D10_FSM_COMPAT_REPORT.md)의 다른 로봇 실행 결함은 당시 기준의 재현이다. 현재 E2E는 두 방향 거절 및 정상 재전달을 검사한다. 결과, 실행 ID와 D7/D11 분리 재현은 [로봇 소유권 수정 보고서](../D10_ROBOT_IDENTITY_GUARD_REPORT.md)에 있다.

## A01 세션 보존 · 2026-12-13

| 항목 | 값 |
|---|---|
| 저장소 및 worktree | CHOI-510/rokey10_b2_3rd_project · /home/eunjeong/rmf_sprint_A/worktrees/A01 |
| 브랜치 | local/rmf-final-20261213 |
| 시작 HEAD | 4bd9bc195262c7e99df352f561a054017c4489a4 |
| D10 + FSM 공존 검증 + 배정 가드 | 7e71bdbb47f8ecd7e45e2848c613f8ba06ae4cbf (fast-forward) |
| D7/D11 병합 및 실제 검증 코드 SHA | 3c3103f11750599a7fae875aacd36d10fa868826 |
| 종료 HEAD | 이 HANDOFF를 추가한 로컬 문서 커밋. 전체 SHA는 인계 디렉터리의 END_HEAD.txt 및 번들의 대상 브랜치에 기록했다. |

기준의 기본 이동은 FSM이며 RMF는 명시적 옵션이다. 기존 요청 원장, 단일 transit 및 구역 잠금 경로를 보존했다. D10 Fake 실행기는 booking의 fleet·로봇 배정을 명령 직전에 검사한다. D7/D11 코드는 장비·이동 정지 근거와 첫 SQLite 종결을 보존한다. A01에서 운영 파일에 추가로 손을 대는 대신 기존 두 이력을 그대로 연결했다.

변경 코드 및 테스트는 repair_control의 equipment.py, fake_equipment_executor.py, reservations.py, rmf_backend.py, scenario_fsm.py, test_fake_equipment_executor.py, test_rmf_ledger.py와 repair_database의 db.py, request_ledger.py 및 tools/d10, tools/d10_compat, tools/recovery_qa다. 세션 기록은 HANDOFF.md, docs/rmf_a01_git_cleanup.md, experiments/issue_026_a01, experiments/issue_026_rmf_backend/comparison_report.md에 있다. 전체 경로는 인계 디렉터리 audit 폴더의 integration-files.tsv 및 final-files.tsv를 참조한다.

### 실제 테스트

| 검사 | 결과 | Run ID 끝자리 |
|---|---|---|
| 기준 / D10+가드 CPU 회귀 | PASS · 145 / 157 | f33daf9d / fc6758ba |
| Jazzy CPU overlay 및 최종 FSM Fake 정비 | PASS · 11개 빌드 · 157 CPU · T001 SUCCESS | 211f6d2b / 7ef6bd78 |
| D7/D11 네이티브 1·2차 | FAIL · 생성 ROS 메시지 미적용 / fixture 경로 오류(12 통과, 1 실패) | 3e08921f / 675755ae |
| D7/D11 Docker 재시험 | PASS · 기존 651d90f QA와 그래프를 사용해 13건 | 6117bdf4 |
| D10 dispatcher + Fake · SQLite | PASS · 11 시나리오 · SQLite 11건. 두 방향 로봇 오배정 거절, 무응답 시 구역 잠금 유지 관측 | 17436e47 / 4d768761 |
| Phase C 본체 Fake (repair_rmf f04d7ec) | **FAIL** · FSM/RMF 소환, E-stop·재개, 재시작 후 취소·정지·신규 요청은 통과. 원장 밖 재전송의 REFUSED 대기 timeout. 다중 로봇은 미실행 | 882e90fb |
| 별도 R2 f552db7 원본 | 빌드 PASS · CPU 179, GUI 3, JS 3 통과. jsdom 부재로 웹 DOM 2건 SKIP | c97be2a1 / 5917691d |

전체 Run ID, 명령, 시간·종료 코드와 D10 측정 CSV는 [실험 기록](../experiments/issue_026_a01/)에 있다. 원본 테스트 출력·로그·DB와 샘플링 자료는 아래 인계 경로의 evidence에 보존했다. 위 시간은 wall time이다. Isaac/GPU·실물 장비/정지·시뮬레이션 시계·센서·스크린샷은 NOT TESTED 또는 N/A다.

### 재현

ROS와 설치 경로는 이 checkout 전용으로 만든다. phase-c 명령은 고정 SHA를 별도 디렉터리에 체크아웃하여 사용한다. Docker 기존 이미지 ID는 sha256:9b04c567fa221b3a5dfd47ab6f1549deda221c00cf5be224f008c1ad28ed1d51이다. 재현용 Docker 스크립트는 network none을 사용한다.

~~~bash
out=$(mktemp -d /tmp/rmf-a01-repro.XXXXXXXX)
export CUDA_VISIBLE_DEVICES= ROS_DOMAIN_ID=168 ROS_HOME="$out/ros"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PYTHONDONTWRITEBYTECODE=1
bash test.sh
source /opt/ros/jazzy/setup.bash
colcon --log-base "$out/log" build --base-paths "$PWD" --build-base "$out/build" --install-base "$out/install" --packages-up-to repair_bringup
source "$out/install/setup.bash"
REPAIR_SMOKE_DIR="$out/smoke" timeout -s INT -k 20 350 bash test.sh --smoke
bash tools/d10_compat/verify.sh "$out/d10"
python3 tools/d10_compat/check_sqlite.py "$out/d10"
bash tools/recovery_qa/verify.sh /path/to/repair_rmf
bash /path/to/repair_rmf-f04d7ec/scripts/verify_control_backend.sh "$PWD" "$out/phase-c" repair-rmf:jazzy
~~~

### 브랜치 정리와 재개

[Git 정리 보고서](rmf_a01_git_cleanup.md)에 브랜치 20개의 유지·정리 후보 근거와 복구 절차를 기록했다. 협동3 로컬 3개는 모두 체크아웃 중이고 GitHub 20개도 유지했다. main squash가 확인된 원격 후보 4개 및 A01 공유 후 원격 후보 4개는 승인 대기다. 열린 PR은 #28, #30, #31이다. Drive에서 관련 bundle을 확인하지 못했다.

1. Phase C 재전송 실패를 먼저 재개한다. evidence/phase-c-e2e/restart의 로그와 DB로 오래된 wire ID가 dispatcher, relay, adapter 중 어디까지 도달했는지 대조한다. 다중 로봇은 재전송 분기가 통과한 뒤 별도 기록한다.
2. A03 결과의 요청 계약을 R2 원본 f552db7과 대조한다. 원본 R2는 WorkRequest/Summon 수정과 DB v5, GUI·웹·CLI 동시 배포를 요구한다. A03는 별도 IdempotentWorkRequest 경로를 작업 중이었으며 당시 인계 커밋이 없었다. 겹치는 관제·DB 변경은 순차 통합한다. R1 이름의 별도 소스는 확인하지 못했다. 기존 L1 기준과 내부 이동 원장은 4bd9bc1 이전 이력에 있다.
3. A02의 별도 repair_rmf 커밋 5edef3133d2ae44cccf66f3f4d34a086f0166d1f를 고정 Phase C와 비교한다. adapter.py, zone_lanes.py, tests/test_zone_lanes.py가 겹친다. 교차 검증은 미실행이다. 본체 WorkRequest → D10, 실측 nav graph 및 zone↔lane, 동시 이동, GPU/Isaac은 미완성이다.
4. 데모 기준이 확정된 뒤 원격 삭제 승인과 팀원 사용 여부를 확인한다. A01 전용 네 브랜치는 A01 SHA가 팀에서 접근 가능한 위치에 보존된 뒤 정리한다.

### 다른 컴퓨터에서 복원

A 데스크탑의 인계 디렉터리는 /home/eunjeong/rmf_sprint_A/handoffs/A01-20261213 이다. A01-final.bundle, SHA256SUMS, END_HEAD.txt, A01-precommit.binary.patch, A01-from-start.binary.patch와 필요 시 audit 및 evidence를 함께 복사한다. A01-precommit.binary.patch는 커밋 직전 staged·unstaged·신규 인계 파일을 포함하며, 최종 bundle에는 모두 커밋되어 있다. R2 및 외부 저장소 별도 bundle은 audit 안에 있다.

~~~bash
cd /path/to/copied/A01-20261213
sha256sum -c SHA256SUMS
git clone -b local/rmf-final-20261213 "$PWD/A01-final.bundle" /path/to/A01-restored
git -C /path/to/A01-restored rev-parse HEAD
cat END_HEAD.txt
git -C /path/to/A01-restored status --short --branch
~~~

bundle 대신 전체 패치를 사용할 때는 4bd9bc1에서 새 작업 브랜치를 만든 뒤 git apply --check와 git apply --index로 A01-from-start.binary.patch를 적용한다. 커밋 직전의 문서·증거만 복원할 때는 3c3103f에 A01-precommit.binary.patch를 적용한다. 패치 경로는 둘 다 인계 디렉터리 바로 아래다.

## A01 6fdbeda 이후 재개

[재개·통합 보고서](rmf_a01_resume.md)에 Phase C 재전송 관측 조건 수정, A02 구역 잠금 계약 불일치, A03 선택 이식과 R2 v5 이관 검증 및 재현 명령을 기록했다. [브랜치 재감사](rmf_a01_git_cleanup.md#6fdbeda-이후-재감사)에서 삭제 가능한 로컬 브랜치는 0개였다.

Phase C 전체 Fake `c700c3c4`와 동일 지연 대조 `14c322f7`이 통과했다. 원본 timeout 재현은 `277a7beb`다. A02 후속 `6ab726f`와 A01 v6의 교차 검증은 `81c7eb8a`와 `3ef4768e`다. A02 전체 이력과 A03의 겹치는 RMF/D10 코드는 보류했다. A03 작업 접수·장비 잠금 통합은 `de7d3ec`, Phase C 검증 도구는 `926f4a5`에 있다.

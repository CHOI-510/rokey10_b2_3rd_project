# 교육장 인수 도구 검증

| Run ID | 결과 |
| --- | --- |
| `run_20261216T182405722158Z_jeong-xps_training_handoff_6bb504d7` | 28개 정차 위치를 계산하고 모델 체크섬의 합성 양·음성 사례를 확인했다. USD 조립 메시지가 JSON stdout에 섞여 후속 파서가 파일을 읽지 못하는 산출물 문제를 발견했다. |
| `run_20261216T182520560314Z_jeong-xps_training_handoff_651c5a23` | USD 조립 메시지를 stderr로 분리한 다음 28개 좌표의 JSON 파싱에 성공했다. 지도·USD 간섭 후보 1개, 정적 통과 27개. 합성 가중치 파일의 승인 해시 일치와 주행 해시 불일치 거부를 확인했다. `check_live.py --help`, 호스트 스크립트 Bash 구문 및 최신 `run.sh system` 신규 인자 7개 확인. 전체 11.467 s(벽시계), 종료 0. |

환경은 Python 3.12.3, OpenUSD 0.26.11, ROS 2 Jazzy, Draft #112 `f5a4266`이며 독립 도구가 작업 트리에 추가된 상태다. 지도는 0.05 m 정적 격자다. USD 후보 몸체 검사 28개, 레이저·안전 지도 후보별 각 1회, 체크섬 합성 사례 2개를 검사했다. GPU A에서의 환경 자동 진단, 실제 ROS 그래프, Isaac, 실제 시연과 감속·파지·제동 측정은 **NOT TESTED**다. 별도 전체 빌드와 기존 테스트 재실행도 수행하지 않았다.

[좌표 도구 재현](PR116_PARKING.md#정적-판정과-현장-검증)에서 CSV 및 JSON을 생성한다. 추가 확인은 Jazzy를 소싱한 터미널에서 다음처럼 재현한다.

```bash
python3 -m json.tool /tmp/pr116-parking.json >/dev/null
python3 tools/training_handoff/check_live.py --help
bash -n tools/training_handoff/check_host.sh
./run.sh system --help

fixture="$(mktemp --suffix=.pt)"
printf 'checksum-only test fixture\n' > "$fixture"
digest="$(sha256sum "$fixture" | cut -d ' ' -f 1)"
REPAIR_TOOLBOX_WEIGHTS="$fixture" python3 tools/training_handoff/check_models.py toolbox --sha256 "toolbox=$digest"
REPAIR_NAV_VISION_WEIGHTS="$fixture" python3 tools/training_handoff/check_models.py navigation
# 마지막 명령은 의도적으로 일치하지 않는 파일을 보냈으므로 종료 코드 1이 합격 조건이다.
```

원본은 `jeong-xps`의 로컬 `/tmp/training-handoff-evidence/training_handoff/<Run ID>/`에 있다. 이 경로에서 `logs/stdout-stderr.log`, `logs/openusd.log`, `config/tools.diff`, 설정 스냅샷, 자원 CSV와 생성 그래프를 볼 수 있다. 파일 크기와 실제 명령은 [실행 메타데이터](evidence/)를 참조한다. 현장 담당자가 가져갈 측정본은 [CSV](parking.csv)와 [JSON](parking.json)이다.

## a4ac9fe 최종 후보

| 검사 | 실제 결과 |
| --- | --- |
| colcon `8a0c6366` | Jazzy CPU 12개 패키지 PASS, 80.797 s(벽시계). setuptools의 pytest-repeat egg 경고가 출력됐다. |
| 관련 회귀 `c789d7c0` | 116 + 264 = 380 PASS. 33개 YAML, Python 컴파일·import, MoveTo/PickPlace 메시지, USD 자산 사전점검 통과. 1–4대, 2PC 분산, 센서·비전 launch 구성 모의 통과. |
| 의존성 | `rosdep check`는 Noble의 `ament_python` 키 2개를 찾지 못했고 이 호스트에 선택 ICP의 `ros-jazzy-rtabmap-odom`이 없다. colcon PASS와 구분한다. GPU A에서 ICP를 사용하기 전에 패키지 설치를 확인한다. |
| 4대 Fake `f2f226ee` | a4ac9fe의 코드와 동일한 Draft 스냅샷에서 네 로봇 액션·관제 등록, 두 로봇 공급·회수 T001 SUCCESS, 122.684 s(벽시계). Fake는 실제 TF·물리 주행을 검증하지 않는다. |
| A/B Fake `59df6559` | 후속 구현에서 T001/T002 공급 및 T003 두 슬롯 묶음 CLEANUP SUCCESS. A/B 각각 재고 2→1→2, 77.183 s(벽시계). |
| 좌표 `2f6dbd27` | OpenUSD에서 범퍼 페어 후보 5개 계산. 집결 4개가 정적 검사 통과했고, 완전한 명목 도킹 스윕 통과는 0개. 운영 좌표 유지. |

이전 CPU 실패 `189a3a7b`, `d0064083`은 최신 주행 회피 선택 필드와 팔 슬롯 불확실 상태가 테스트 목에 없어서 발생했다. 기본 동작을 바꾸지 않고 목을 갱신했다. 흡착 테스트 초기 `a3c2416a`는 import 경로 오류 후 `700f023f` 22 PASS로 재실행했다. `59df6559` 전 첫 별도 Fake는 노드 발견 전에 속도 파라미터를 요청해 종료했으며 대기 후 재시도했다.

캡처 원본은 개발 호스트의 `/tmp/v2-operations-evidence/operations/<Run ID>/` 및 `/tmp/v2-final-evidence/integration_cpu/<Run ID>/`에 있다. ROS 로그, 설정 스냅샷과 diff, CSV, SQLite 결과는 해당 호스트에서 열 수 있다. 작업공간에는 경량 메타데이터와 정차 후보 결과를 보존했다.

```bash
./run.sh build --executor sequential
bash tools/training_handoff/verify_candidate.sh
python3 tools/experiment/record_run.py run --experiment integration_cpu --issue '#111 #112' \
  -- bash tools/training_handoff/verify_fake_session.sh
```

현장 물리 검증은 BLOCKED다. 원거리 배치용 운반 자세·적재 외곽·예약 구간, 흡착용 장면 waypoint·모델, 홈 걸림 복구, 실제 배치 및 GPU 부하와 DDS 분산 재현이 남아 있다.

최종 설치본 Fake `131d785b` PASS, 종료 코드 0, 79.988 s(벽시계). 두 공급과 묶음 CLEANUP의 T001/T002/T003 완료, A/B 재고 각 2→1→2 및 한 번의 회수 왕복을 확인했다. 기동 중 DDS 탐색 대기 후 속도 설정이 성공했다.

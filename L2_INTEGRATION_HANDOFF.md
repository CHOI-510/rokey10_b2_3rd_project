# RMF 제품 통합 체크포인트

기본 실행은 `pc_b.launch.py`의 `move_backend:=fsm`이며 `reservations`도 같은 실행기를 선택한다. `move_backend:=rmf`는 RMF 이동 실행기를 선택한다. 작업 배정과 시나리오는 기존 관제가 관리한다. 위치·지도 연계와 L1 정책은 `repair_common/config`에 둔다. Strict CPU 검증의 두 로봇 그래프는 B03 시험 입력이다. 정비소에서 Strict L2 통합을 완료하려면 Common 경로를 쓰는 두 로봇의 실제 관제 booking/권한을 연결하고 교차 동선을 검증해야 한다.

B03 Adapter `bafe4f9c49a18ef7a24e6eaea4b5a548d2823525`는 만료된 움직임 구간에 새 MoveTo UUID를 발급하기 전에 RMF의 `replan()`을 요청한다. 기존 승인, Schedule 버전, 창, 정차 확인을 유지한다. Adapter 회귀와 일반 이동 중 재계획은 PASS였다. 장시간 Action 종결을 지연시킨 시험은 두 차례 재계획 요청과 이후 새 승인 실행을 기록했으나 robot1 종결 대기에서 시간 초과했다. 실제 RMF 재협상 지연과 승인 시각 경쟁이 남아 있다.

Recorder는 `4be1f365ec1ce1b1ef4056f131513b2e7d9f8ae1`의 `tools/l2_validation`과 동일하다. 새 실행의 오프라인 import는 `A02 pose record outside launch interval`로 UNVERIFIED였다. 라이브 Recorder에서 동일 실행 ID 및 예약 보유·해제 스냅샷을 사용해 다시 판정해야 한다.

## 후속 협동 운반과 제어권 전환

- 관제의 작업 배정·시나리오 실행 층에서 두 로봇을 대상으로 외부 실행기 인계 상태를 관리한다. 이동 백엔드와 기존 ROS 서비스·Action 계약을 재사용한다.
- 외부 실행기 인계 전 두 로봇에 신규 배정과 이동 요청을 막고 기존 RMF/MoveTo/Nav2 Action을 종결한다. 갱신되는 pose와 odom으로 실제 정차를 확인한 뒤 두 로봇의 제어권을 함께 넘긴다.
- 외부 제어권이 유효한 동안 관제·Adapter의 MoveTo 송신과 Nav2 속도 출력을 차단한다. 두 로봇의 점유와 협동 경로의 교통·장비 인터락을 유지한다. 일반 RMF 이동을 수락하기 전에 협동 경로의 점유 표현을 Schedule 또는 보수적인 구역 차단으로 검증해야 한다.
- 외부 실행기가 끝날 때 두 로봇의 정차와 현재 점유를 확인하고 관제 및 Schedule 위치를 동기화한 뒤 제어권을 반환한다. 정차 또는 소유권이 불확실하면 예약과 재배정 금지를 유지한다.

## 검증 기록

- L1 Common 그래프와 보존 매니페스트가 일치했다. `run_20261214T014714750204Z_jeong_l1-terminal-graph_5821240f`에서 3 PASS, 1 SKIP. 이전 Isaac 원본 타임라인을 로컬 경로에서 찾지 못했다.
- 기존 장비·팔·GUI·Web 등을 포함한 Bringup과 Adapter 관련 12개 패키지 빌드 PASS. C_QA 원장·늦은 Action·Recorder 시험 42 PASS. 로컬 원본은 `/tmp/rokey-b2-runs`와 `/tmp/rokey-b2-l1-product.45ao6yHx`에 있다.
- CPU Schedule 및 두 Fake 로봇 양방향 2.402 m, 이동 중 재계획 2.405 m. Adapter 시험이 실행 중 수집한 Fake 공통 지도 중심 간 최소 거리다. 실제 물리 분리, GPU, Isaac은 NOT TESTED.
- C_QA 미커밋 원본의 추적 diff와 미추적 tar는 `/tmp/rokey-b2-cqa.IOLH9i0c`에 보존했다. 원본 Worktree에서 수정하거나 초기화하지 않았다.

기존 B03 시험의 재현 명령은 프로젝트 루트에서 `bash tools/l2_safety/verify_cpu.sh ADAPTER_WORKTREE NEW_OUT bidirectional moving-replan moving-terminal-hold`이다. 단위·실행 결과와 명령은 `/tmp/rokey-b2-runs/experiment_index.csv` 및 각 run의 `commands.sh`에 있다. 이 경로들은 현재 호스트 로컬이다.

L1 최종 재시험 `run_20261214T022118230883Z_jeong_l1-yaw-restored_d864ead9`은 18개 Common 목적지 이동, 중복 실행 방지, E-stop 취소·복귀를 통과했다. Fake pose 드리프트는 벽시계 1.5 s 동안 0.0 m였다. 같은 실행의 기본 reservations 관제 및 오프스크린 Qt 회귀도 통과했다. 로그 및 측정 JSONL은 호스트 로컬 `/tmp/rokey-b2-l1-product.45ao6yHx/l1-yaw-test`와 `default-fake`에 있다.

라이브 Recorder 실행 `run_20261214T022458509952Z_jeong_l2-recorder-live_731f0fe2`은 두 booking 완료, 권한·협상·재계획 상관관계 PASS를 기록했다. 두 Fake 로봇 중심 간 Recorder 최솟값은 2.445 m, 관측 범위 100%, 임계값 1.440 m였다. 필수 진행 판정이 UNVERIFIED여서 종합 종료 코드는 2다. 관제 예약 해제의 라이브 판정은 이 재계획 실행에 포함되지 않았다. 원본은 호스트 로컬 `/tmp/rokey-b2-live-1797215098/recorder`에 있다.

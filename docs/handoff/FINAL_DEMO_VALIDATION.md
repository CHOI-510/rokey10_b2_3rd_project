# 최종 시연 통합 검증

기준은 `af57cc17`, 로봇팔 물리 성공 구현 기준은 `5e99ced`다. 원격 헤드로 #134·#141 ⊂ #143, #135 ⊂ #139, #138 ⊂ #136을 확인했다. #111·#114·#132·#79는 기준선을 재사용했고 #123은 제외했다. `origin/main`은 통합 브랜치의 조상이다.

| 대상 | 이식 커밋 | 검증과 잔여 조건 |
| --- | --- | --- |
| #143 / #134·#141 | `1b0b7552` | 충전 경유지, 단건 흡착, 센서 다중 주행 코드 통합. S/L 물리 검증 완료 전 surveyed 게이트 유지 |
| #137 | `367c8047` | 랜덤 작업대 재배치 서비스와 공구상자 회수 연결. 재검출·반납 물리 미실행 |
| #139 / #135 | `485d4db4` | 차량 유도선·경로 점유 인터록 통합. 차량 입출고 실물리 미실행 |
| #140 | `ae0c4bff` | 작업자 복구 상태·서비스 및 메시지 포함 Jazzy 빌드 PASS. 수동 성공 후 재개 미실행 |
| #136 / #138 | `e61934c2` | private DB 초기 시드·재시드에서 시연 재고 8종 확인. GUI Timeline 및 분산 cold restart 미실행 |
| 리프트·HMI | `fc60dbdb`, `6426c631`, `ab1efcce`, `6fe2bba7` | 진입·이탈·충전 조합 세 경로 CPU PASS. 리프트 단독 경로 0.25 m, 충전 포함 BT 0.10 m. 실제 침범·충돌 미측정 |

## 시험 결과

| 대상 | 결과 | Run ID |
| --- | --- | --- |
| Jazzy V2 빌드 | PASS · 12개 패키지, 47.329초 wall, 종료 0. Open-RMF 선택 확장 제외 | `run_20261217T211703655113Z_jeong_final-demo-build_0b026357` |
| `./test.sh` | FAIL · 255 통과, 41 실패. 레이아웃 간격·기준 위치 단언, 구형 메시지·테스트 더블에 차량/복구 상태 미반영, Fake 공정·클라이언트 단언 실패 | `run_20261217T211703654602Z_jeong_final-demo-cpu_1ac3a3c2` |
| 지도 · 물리 인스턴스 | PASS · 두 PGM 차이 각각 0칸. 통일 장면 구성에서 공구정리대 2곳 여덟 슬롯 Prim 확인. 처음 세 실행은 OpenUSD 모듈/링커 경로 문제 | `run_20261217T211859788568Z_jeong_final-demo-map-linker_ae38b2c6` |
| 경유지·DB·GUI 집중 검사 | 경유지 3조합과 시연 초기 재고·DB 리셋 일치. pytest 31 통과, GUI 상태 사유 호환 1 실패. 수정 후 해당 GUI 파일 6건 PASS | `run_20261217T212052986352Z_jeong_final-demo-focused_dc8e170a`, `run_20261217T212142337227Z_jeong_final-demo-gui-fix_2f38d5c3` |
| ROS Fake 기본 | FAIL · A/B 접수, robot1 MoveTo 수락 5초 초과, 전체 70초 timeout | `run_20261217T211838712707Z_jeong_final-demo-fake_7c221fc1` |
| ROS Fake 슬롯 · loopback DDS, 준비 대기 6초 | PASS · A/B 공급·충전 복귀. DB T001 SUCCESS, 각각 재고 4→3, `tool_rack_a1` 및 `tool_rack_2_b1` 예약과 robot1/2 인계 확인. 종료 0, 61.926초 wall | `run_20261217T212150673034Z_jeong_final-demo-fake-slots_e73533aa` |
| 후속 Jazzy 재빌드 | PASS · 12개 패키지 | `run_20261217T212318257320Z_jeong_final-demo-build-final_5776e601` |
| Headless Isaac 5.1, robot1, domain 197 | BLOCKED · 장면에서 물리/렌더링 60 Hz 설정 출력, `/clock`과 `/robot1/scan` 준비. Nav2 시작 시 `rtabmap_odom` 누락으로 종료 1. 후속 CLI는 관제 상태 토픽이 없어 요청 전에 종료 | `run_20261217T211805356292Z_jeong_final-demo-isaac-one_8ef10bf0`, `run_20261217T211845939501Z_jeong_final-demo-p0-request_c8071a27` |
| Headless 단일 P0 재시도 | FAIL · 격리 ICP 의존성 추가 후 robot1 READY, T001 접수. Nav2가 `toolbox_scan` 진입에서 240초 wall 시간 초과. 작업 FAILED, A 재고 4개 복원. 파지·회수 미도달 | `run_20261217T212512548120Z_jeong_final-demo-isaac-one-retry_e5d4db61` |
| Headless 2대 · 차량 | 2대 READY PASS. 차량 입고는 robot2 위치 만료로 차단, 실제 입고 및 운행 중 로봇 예약 차단 미실행. 최초 2대 기동은 이전 시험 래퍼 종료 뒤 잔류 Kit가 보호 잠금에 걸림 | `run_20261217T212958689489Z_jeong_final-demo-dual-equipment_c17fef0d`, `run_20261217T213115816330Z_jeong_final-demo-dual-equipment-clean_064291ab` |
| Headless 3대 · Web | PASS · robot1/2/3 READY, HTTP 설정, rosbridge의 S/L 검증 게이트 거절 및 작업자 복구 잘못된 입력 거절 확인. 전방 체크포인트 누락으로 동시 주행·조작 NOT TESTED. CCTV 제외, 종료 0, 72.046초 wall | `run_20261217T213300411562Z_jeong_final-demo-three-web_3c9bf7fb` |

Headless 자원 표본은 1초 wall 기준으로 수집했다. P0 재시도의 이동 중 AMCL 단일 샘플은 (-7.078, -7.257) m다. 연속 궤적, 실제 주기, 충돌·파지·슬롯 반납 및 복귀 성공 측정은 N/A다. 현재 CPU 테스트의 네 레이아웃 단언을 맞추려고 기준 좌표나 성공 기준을 조정하지 않았다.

## 관제 연결과 다음 판정

| 요청 | 실제 연결 | 물리 E2E 판정 |
| --- | --- | --- |
| 공구상자 A/B | GUI/Web `WorkRequest` → 슬롯 할당·재고 DB → `ScenarioRunner` → MoveTo·Detect·PickPlace → 정비구역 인계 | 단일 A CLI 요청 FAIL · 첫 이동 시간 초과 |
| 공구상자 회수 | GUI/Web `CLEANUP` → `ToolboxCleanupRunner` → 작업대 재배치 서비스·재검출 → 원래 슬롯·재고 반영 | NOT TESTED |
| 판매 3종 | 단건 `WorkRequest` → 진열품 공급 FSM → 윗면 관측·PickPlace·트레이 스캔 → DB/복귀 | NOT TESTED |
| 흡착 S/L | 단건 `WorkRequest` → `stock_validation` 게이트 → 스캔·동적 접근·흡착 → 작업대·복귀·DB | NOT TESTED |
| 범퍼 | 운영 `REQUEST front_bumper` → 동선 예약·대피 → 협동 브리지의 메카넘 모드 → 결과·재고 | NOT TESTED |
| 리프트·차량, 작업자 복구, Stop/Play | 장비·복구 서비스 및 세션 감독 → 상태 메시지·DB | NOT TESTED |

협동 운반의 바퀴 제어권 간섭, 복귀 AMCL, 로봇 2·3대 주행, 작업대 재배치, GUI와 분산 실행은 미확인이다. 2대 기동에서 전방 검출기의 시스템 Python에 torch가 없어 조작 비전과 동일한 환경 변수 접두사를 적용했다. 승인된 전방 모델은 데스크탑에 없었고, 내려받은 공개 체크포인트는 저장소 지정 SHA-256과 달라 사용하지 않았다. 동시 주행의 교행 기능은 센서 주행과 조합이 제한되고, 격리 탈출은 검증된 차체 조건이 필요하므로 실행 기본값을 바꾸지 않았다.

## 재개

[실행 가이드](FINAL_DEMO_RUNBOOK.md)에서 ROS 의존성 확인 후 단일 로봇 공구상자 공급·회수, 2대·3대 동시 주행과 협동, 이후 GUI·분산 Stop/Play 순으로 수행한다. 지도 검사에는 OpenUSD가 구성된 Python을 사용한다.

```bash
./run.sh build --packages-skip repair_openrmf
ros2 pkg prefix rtabmap_odom
./test.sh
python3 tools/layout/check_shop.py
```

[검토된 메타데이터와 요약](../../experiments/final_demo_integration/)을 Git에 보존했다. 원본 로그·스냅샷은 집 데스크탑 `/tmp/final-demo-runs`에 있으며 그 호스트에서 해당 Run ID의 `logs/stdout-stderr.log`를 연다. 공유 스토리지에는 복사하지 않았다. 저장소의 [Web 프로브](../../experiments/final_demo_integration/probe_web.py)는 단독 실행에서 Web을 켜고 초기 재고를 확인한 뒤 `python3 experiments/final_demo_integration/probe_web.py`로 재현한다. 공구상자 상태 감시는 [P0 모니터](../../experiments/final_demo_integration/monitor_p0.py)를 사용한다.

## 추가 재현

- Jazzy 액션 메시지로 순서 외·오래된 피드백 거절, 충전 반경 0.10 m, 통과 지점 재요청 제외를 확인했다. 종료 0. `run_20261217T212705656451Z_jeong_final-demo-route-feedback_f9cf7b1d`
- 첫 DB 오프라인 검사는 파일 복사본에서 WAL이 빠져 백업 내용 확인에 실패했다. SQLite backup으로 다시 복제한 뒤 초기 A/B 4개씩·작업 0건으로 복원됐고, 별도 백업에 공급 후 A/B 3개씩 및 작업 1건이 남았다. 종료 0. `run_20261217T212616305523Z_jeong_final-demo-db-reset_c812c60a`, `run_20261217T212628738697Z_jeong_final-demo-db-reset-wal_dfef9037`
- `rtabmap_odom`과 라이브러리는 시스템 설치 없이 `/tmp/final-demo-rtabmap-stage`에 임시 추출했다. 최초 라이브러리 경로 검사에서 `not found`가 출력됐고, 재시도 스크립트에서 아키텍처별 경로를 추가한 후 실제 ICP·Drive Gate 준비와 P0 요청 수락을 확인했다. `run_20261217T212404197383Z_jeong_final-demo-rtabmap-stage_872a9c66`

## PR #144 CPU 회귀 41건 재검증

최초 실패는 기존 로그 `run_20261217T211703654602Z_jeong_final-demo-cpu_1ac3a3c2`를 재사용해 분류했다. 좌표, 에셋, V2 패키지 참조, 팔 시퀀스 및 60 Hz 설정은 그대로 유지했다.

| 최초 실패 | 구분 | 수정 및 유지한 판정 |
| --- | --- | --- |
| 장비·동선·lane 27건 | 구형 상태/경로 fixture와 Fake 실행 결함 | Fake 장비는 이미 사용하던 이름 기반 구역 잠금을 사용한다. Isaac 경로 토픽을 요구하던 결함을 수정했다. 구형 구역·lane 테스트는 해당 계약을 명시하고, Isaac 경로 누락 시 명령 전 거절 및 잠금 미획득을 별도 검증했다. |
| 대피 1건 | 구형 메시지 및 실제 대피 결함 | 현행 WAIT_OPERATOR를 시험 환경에 반영했다. 동서 피난점이 모두 범퍼 경로 안이면, 경로 밖이고 다른 로봇이 점유하지 않은 본인 충전소를 기존 대피 절차의 예비 후보로 사용한다. |
| 좌표·에셋 4건 | 구형 배치 계약 | 공구상자 두 정리대·8슬롯과 스캔점 관계, 수령 대기열과 트레이 정렬, 리프트 대기점의 차체 간격을 검사한다. 독립 주차 위치의 최소 간격과 다른 대기점의 기준을 유지한다. |
| 장비 늦은 수락 1건 | 취소 시점 계약 | 전송 전 취소와 전송 후 수락 지연을 구분한다. 늦게 수락한 goal 취소 단언을 유지한다. |
| 품목 3건 | 실행 프로필 및 단건 요청 계약 | S/L은 슬롯 Fake의 PickPlace 경로와 DB를 사용한다. 혼합 하드웨어 배정기와 혼합 요청 거절을 각각 검증한다. |
| 로봇·비전·정리 5건 | 구형 응답·클라이언트 더블 | 액션 최종 상태, Detect 로봇 레지스트리, Fake 로봇 이벤트 사유를 맞췄다. 주행 및 실패 판정은 유지한다. |

실행 명령은 `./test.sh`다. 첫 재실행은 290건 통과·6건 실패, 다음은 295건 통과·2건 실패, 코드 `d6a19bf0`에서는 **297건 통과**(27.77초, 종료 0)였다. 테스트 1건은 Isaac 차량 경로 누락 거절을 확인하기 위해 추가했다. GitHub CI의 최초 수집 실패는 ROS 없는 환경에서 `action_msgs`를 제공하지 않은 시험 스텁에서 발생했다.

- `run_20261217T231518933097Z_jeong_pr144-cpu-regression_d7ca1337`
- `run_20261217T231702277057Z_jeong_pr144-cpu-regression-confirm_e2ce68bc`
- `run_20261217T231803361821Z_jeong_pr144-cpu-regression-final_666de0f7`

이번 회귀 수정에서는 Isaac을 재실행하지 않았다. 본인 충전소 대피와 나머지 물리 E2E는 공용 GPU 노트북에서 확인해야 한다.

# 교육장 60 Hz 최종 시연 통합 — 2026-12-18 실행 기록

> **먼저 밝혀 둡니다: 이 기록의 코드는 시연 녹화 일정에 맞추느라 급하게, 막히는 곳을 그때그때 고치는 식으로 만든 것입니다.**
> 막힌 구간만 고쳐 바로 다시 돌리는 방식이라, 원인 분석이 얕거나 우회책에 가까운 수정이 섞여 있고,
> 시연을 빨리 찍기 위한 지름길 옵션(중간 상태에서 시작하기)도 들어 있습니다.
> Step 1→7 한 사이클을 처음부터 끝까지 한 번에 통과한 실행은 **없습니다.** 각 구간은 따로따로 통과했습니다.
> 병합 전에 아래 "미검증·부채" 항목을 반드시 정리해야 합니다.

- 브랜치: `integration/final-demo-60hz-e2e` (기준 `2dcd523`, PR #145)
- 실행 PC: 교육장 GPU 노트북 `IsaacSim01` (RTX 5080 Laptop 16 GB, Isaac Sim 5.1.0) + 관제 노트북 LG gram (GPU 없음)
- 멀티 PC 구성: GPU PC = 시뮬·주행·팔·비전(`--layout two --host gpu_a`), gram = 관제·HMI·실행기(`--host ops`), 유선 10.10.0.0/24, `ROS_DOMAIN_ID=138`
- 시연 범위 변경(사용자 결정): **흡착 로봇(robot3)과 L/S 재고박스 공급 제외** (`--no-suction`). 그 결과 Step C(`arm_path_surveyed` 해금)는 이번 범위에서 빠짐.

## 1. 결과 요약

| 구간 | 결과 | 근거 실행 |
| --- | --- | --- |
| Step 1 차량 1 입고 | PASS (70~100 s wall / 약 30 s sim) | mp1~mp12 다수 |
| Step 2 공구상자 A 요청 | PASS | mp1~mp12 다수 |
| Step 3 차량 2 입고 + 동선 대피 | PASS (경로 밖 로봇은 제자리 정지) | mp7, mp8, mp9, mp11, mp12 |
| Step 4 공구상자 A 공급 → 충전소 복귀 | PASS | mp8, mp9 |
| Step 5 공구상자 B → 리프트 2 | PASS | mp9, mp13, mp17 |
| Step 6 리프트 1 정리(공구상자 A 반납) | 작업 PASS, 단 1회는 테이블 앞 출발에서 정지 | mp13, mp17 (mp9는 출발 정지) |
| Step 5·6 동시 진행 | PASS (13분 40초) · 실행기 마지막 점검 1건 FAIL(아래) | mp17 |
| Step 7 협동 범퍼 운반 | 시뮬에서 안착까지 PASS(dxy 13 mm, dz 1 mm, tilt 0°), **관제 기록은 FAILED** | mp14_a2 |
| Stop/Play | **미검증** | — |
| Step 1→7 한 사이클 연속 | **미달성** | — |

## 2. 실행 이력 (실패 포함 전부)

| Run | 조건 | 통과 단계 | 멈춘 곳 → 원인 |
| --- | --- | --- | --- |
| tc_run1 | 단일 PC, 로봇 3대 | Step 1 (188 s wall) | 너무 느려 수동 중단 |
| tc_run2 | 단일 PC, 3대 | Step 1~3 | Step 4 `No module named 'ultralytics'` → 비전 Python 래퍼 |
| tc_run3 | 단일 PC, 3대 | Step 1~3 | Step 4 `timeout_tray_pick_above` → 회수 목표를 매 프레임 바꿔 팔이 출발 못 함 |
| mp1 | 멀티 PC, 3대 | Step 1~3 | Step 4 옆 정리대의 공구상자 A를 검출 → 기본 슬롯 영역으로 검출 제한 |
| mp2 | 멀티 PC, 2대 | Step 1~3 | Step 4 `toolbox_regrasp_unverifiable` |
| mp3 | 부분 | — | Step 4 `toolbox_tray_drift_unverifiable` → 상자 실제 위치로 재파지 목표 계산 |
| mp4~mp6 | — | — | 제 재시작 스크립트 실수(프로세스 중복·자기 종료)로 무효 |
| mp7 | GPU 비전 | Step 1~3 | Step 4 홈 회수 닫기에서 상자를 놓침 → 적재 때 검증된 손가락 각도로 닫기 |
| mp8 | | Step 1~4 | Step 5 robot2 손목 카메라 무응답 → 트레이 스캔이 렌더 프로덕트를 실행 중 `destroy()` |
| mp9 | | Step 1~5 | Step 6 공구 테이블 앞 출발 시 Stop 영역에 걸려 정지 → 테이블에서 곧장 뒤로 빠지는 경유점 |
| mp10 | 속도 상향 시험 | — | robot1 Nav2 기동 실패(FastDDS 응답 유실)로 재시작 |
| mp11 | | Step 1~3 | Step 4 관제가 로봇 위치를 1초 안에 못 받음 → 대기 5초로 |
| mp12 | | Step 1~3 | Step 4 충전소 정렬 실패(이동 속도 상향 영향 의심) → 속도 설정 원복 |
| mp13 | 공급 완료 상태에서 시작 | Step 5·6 | Step 7 "로봇 두 대 필요" 거절 → 아래 mp14 원인과 같음 |
| mp14_a2 | 정리 완료 상태에서 시작 | Step 7 (시뮬) | 관제 FAILED: 오전 실행의 협동 서버가 남아 서버 2개 → 옛 서버가 거절 응답 |
| mp15 | 공급 완료 상태 | — | robot2 리프트 1 트레이 앞 Stop 영역 정지, 이후 Isaac 정상 종료(원인 미확인) |
| mp17 | 차량 리프트 정차 상태 시작 | Step 5·6 동시 | 실행기 마지막 점검: robot1이 리프트 2 경계를 0.2초 스침(경계 1 cm 이내) |

## 3. 성능 측정 (Isaac 단독, 로봇 2대)

- RTF: 로봇 3대·매 프레임 렌더 0.16 → 렌더 2프레임에 1번 + 라이다 경량화 0.30 → 로봇 2대 0.46~0.49.
- 한 프레임(약 36 ms) 구성: 렌더 프레임의 물리+렌더 약 23 ms, 물리 전용 프레임 약 6~7 ms, ROS 발행·라이다·팔·장비 합계 약 6~7 ms.
- GPU 물리(`enableGPUDynamics`): RTF 0.25로 오히려 느림. Fabric 장면 동기화: Play 직후 `libusdrt.population` 세그폴트(CPU/GPU 물리 모두).
- 차량 2대 리프트 정차 비용: 차량 없음 0.479 / 0.463, 차량 2대 0.460 → 측정 오차 범위. 차량 충돌 단순화는 하지 않음.
- 병목은 CPU 한 스레드(GPU 사용률 8~27%). 메카넘 롤러 48개(로봇당 강체 97, 관절 96)와 렌더 파이프라인이 대부분.

## 4. 미검증·부채 (병합 전 정리 필요)

1. **Step 1→7 연속 통과 없음.** 구간별 통과뿐이다.
2. **Stop/Play(평가 항목) 미검증.**
3. **지름길 옵션은 시연 녹화용**이다: `--resume-supplied`, `--resume-cleaned`, `--park-vehicle`, `--preplace`, `preloaded_handoffs`, `equipment_start`. 실제 운영 경로가 아니며, 상자 위치는 실측 좌표를 코드에 박아 넣었다.
4. **Stop 영역 정지**: 테이블·트레이 앞 출발 시 LiDAR Stop 영역에 걸려 멈추는 문제는 공구 테이블만 경유점으로 우회했다. 리프트 트레이 앞(mp15)과 충전소(mp12)에서도 같은 증상이 있었고 근본 원인(정차 위치가 장애물에 너무 가까움)은 그대로다. 두 번은 Stop 영역을 잠깐 끄는 수동 조치로 빼냈다.
5. **기동 불안정**: FastDDS 서비스 응답 유실로 Nav2 lifecycle 일부가 안 올라오는 일이 반복됐다. 스크립트에서 `Managed nodes are active` 개수를 세어 재기동하는 우회만 했다.
6. **이동 속도 상향 원복**: MPPI `prune_distance` 상향은 충전소 정렬 실패와 겹쳐 되돌렸다. 인과는 확인하지 못했다.
7. **mp17 리프트 경계 스침**, **mp15 Isaac 종료 원인** 미확인.
8. 진단 로그 `_log_tray_pick`(arm_link.py)는 남겨 두었다.

## 5. 원본 로그 위치 (Git 미포함)

- 관제 노트북: `~/ws_cobot_pjt3/e2e_runs_ops/<run>/` (orchestrator.log, up.log, run.db, report.json, measurements.csv, git_diff.patch) — 전체 8.8 MB
- GPU PC(`IsaacSim01`): `~/3rd_project_ws_final_demo_60hz_e2e/e2e_runs/<run>_gpu/` (up.log, telemetry.json, gpu.csv), 측정 `profile_*`, `veh_*.txt`, `cam_probe/`, 게이트 `gates_final/` — 전체 44 MB
- 상세 표는 같은 폴더의 `training_center_runs_20261218.json`.

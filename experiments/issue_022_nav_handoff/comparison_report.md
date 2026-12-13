# Issue #22 주행 인수 검증

## 조건과 기존 자료

- `feat-1st-prep`에서 `origin/main`의 `908e881`을 `e370d3c`로 병합했다. 충돌은 없었다. 좌표 변경과 미추적 주행 파일을 보존했다.
- 1차 기준은 [기존 리프트 비교표와 그래프](../issue_022_lift_integration/comparison_report.md), [이전 복제 센서·리프트 기록](../issue_022_lift_integration/run_004_dual_physics_scan/report.md)이다. 기존 272초 실행에서 확인한 리프트·팔·독립 cmd_vel 시험은 반복하지 않았다.
- 검증은 GPU 로컬 PC, Domain 138에서 했다. 테스트 중 팀 DDS 파일은 유지했다. 로컬 격리 조건은 `127.0.0.1`만 남긴 별도 Fast DDS 프로필 사본이다.

## 지금까지 확인한 결과

| 구분 | 결과 | 근거 |
|---|---|---|
| 단위 테스트 | 팀 테스트 105개와 기존 주행 판단 테스트 6개 통과 | `run_20261212T070303291744Z_IsaacSim16_issue_022_nav_handoff_36ff0bbb` |
| RTX 기본 경로 | 두 대를 생성한 뒤 메모리 오류 재현. 55.054초 시험 상한에서 종료 | `run_20261212T070416426092Z_IsaacSim16_issue_022_rtx_dual_e20102fa/isaac.log` |
| RTX Motion BVH 진단 | 로컬 DDS와 임시 Motion BVH 비활성 조건의 공식 RTX 경로. 3,200빔 스캔 robot1 24개, robot2 25개 수신. 연속 관측 4.69초 뒤 종료. 충돌 스택의 상위에 USDRT population·scenegraph와 PhysX가 나타났다. 기본값 변경 없음 | `run_20261212T071343604103Z_IsaacSim16_issue_022_rtx_dual_d3a81939/isaac.log`, `rtx_summary.json` |
| PhysX 초기 시험 | 센서 준비 후 Nav2를 실행했지만, 약 1초와 459초의 스캔 시각이 섞이고 TF 버퍼가 반복 초기화됐다. 양쪽 AMCL은 active, planner와 BT Navigator는 inactive | `run_20261212T070613077888Z_IsaacSim16_issue_022_physx_dual_fd8adb24/nav.log` |
| PhysX 로컬 격리 | 센서 준비 후 양쪽 AMCL·planner·BT Navigator active. 같은 실행의 후반에도 양쪽 planner active 확인 | `run_20261212T070816879446Z_IsaacSim16_issue_022_physx_dual_4ef81523/nav_summary.json` |
| PhysX 동시 MoveTo | 두 목표 동시 접수. 양쪽 Nav2 접근 성공. 상위 MoveTo는 두 대 모두 정차 시간 초과로 abort. 최종 XY 오차 0.01193m와 0.01218m, 관측된 최소 중심 간격 2.955m | 같은 Run의 `nav.log`, `nav_summary.json`, `measurements.csv` |
| PhysX 5분 유지 | 실제 센서·측위 관측 루프를 wall 300초까지 유지했다. 마지막 CSV 표본은 299.91초, 로봇당 1,444개이며 시뮬레이션 시각은 약 4.19–379.71초다. MoveTo 성공 판정은 별도 | 같은 Run의 `measurements.csv`, `nav_summary.json` |

시각 혼선은 센서 준비 순서만 바꿔서는 사라지지 않았고 로컬 격리에서 재현되지 않았다. 섞여 들어온 패킷의 원격 출처는 식별하지 못했다. 정밀 정차 허용치를 조정하지 않았으며, 이 결과로 MoveTo 성공이나 충돌 방지 성능을 판정하지 않는다. 이전에 실패한 USD Scene Delegate 전환 시험은 반복하지 않았다. 새 RTX 진단에서도 충돌해 추가 반복을 중단했다. 충돌의 근본 원인과 기본 RTX 안정성은 미확정이다.

## MoveTo 완료 판정 후속 변경

`run_20261212T072429460530Z_IsaacSim16_issue_022_move_to_stop_9a7ad8c6`에서 위치·방향 허용 범위를 넓힌 뒤에도 기존의 좁은 순간 속도 기준으로 두 MoveTo가 시간 초과됐다. 저장된 오도메트리와 측위 기록의 1초 구간에서 위치 변화는 최대 약 3.5mm였다. 최종 판정은 목표 오차 10cm·3° 이내에서 유효한 측위와 오도메트리로 1초 동안 위치 변화 1cm, 방향 변화 1° 이하를 확인한다. 순간 속도의 상한은 기존 Nav2 정차 검사기의 값을 적용한다. 최종 변경의 실제 MoveTo 성공 반환은 최종 통합 시험에서 검증한다. 이번 변경 후 시뮬레이션과 5분 유지 시험은 재실행하지 않았다.

## 재현과 원본 열람

원본 및 계측은 GPU PC의 로컬 `/tmp/repair-issue22.1k1gJY/runs` 아래에 있다. 각 Run의 `metadata.json`, `commands.sh`, `config`, `logs`를 참조한다. 팀 공유 폴더에 업로드된 경로는 아니다. Isaac 및 Nav2의 원본 로그, 원시 CSV는 저장소에 복사하지 않았다.

기본 RTX 재현 명령은 `ROS_DOMAIN_ID=138 isaacpjt/repair_shop/run_isaac.sh --headless --robots robot1,robot2`다. PhysX는 같은 명령에 `--physics-lidar`를 붙였다. 두 로봇의 최신 `/scan`·`/odom`, 스캔 프레임 TF와 `/clock`을 확인한 후 `ros2 launch repair_bringup pc_a.launch.py robots:=robot1,robot2 fake_manip:=true`로 Nav2를 시작했다. 로컬 시험의 헤드리스 실행·정리·측정 스크립트는 같은 PC의 `/tmp/repair-issue22.1k1gJY`에 있다.

# PR #30 안정화 후속 기록 (2026-12-12)

| Run ID | 조건 | 결과 | 한계 |
|---|---|---|---|
| `run_20261212T140543940627Z_jeong-xps_issue_022_nav_handoff_2bdc1355` | 좌표 수정 전 CPU unit | FAIL: stock/wait 중심 간격 0m, 104 passed / 1 failed | 실패 진단 보존 |
| `run_20261212T140757445412Z_jeong-xps_issue_022_nav_handoff_8b4d02e5` | localhost domain 177 smoke | unit 105 passed; smoke FAIL | 실행 셸에서 workspace overlay를 source하지 않음. 기존의 미빌드 판단은 부정확 |
| `run_20261212T140843436160Z_jeong-xps_issue_022_nav_handoff_85732811` | ROS Jazzy sourced Nav test | collection FAIL | ROS `geometry_msgs` 미설치 |
| `run_20261212T141423333904Z_jeong-xps_issue_022_nav_handoff_a631e8da` | lift_1 wait footprint 후보 | FAIL: 430/1,927 samples occupied | 실패 설정/로그 보존 |
| `run_20261212T141513767563Z_jeong-xps_issue_022_nav_handoff_6b252f83` | 수정한 wait/park footprint | PASS: 9 poses × 1,927 samples, 모두 free/inside | 정적 map만 |
| `run_20261212T141528430681Z_jeong-xps_issue_022_nav_handoff_9c098218` | 최종 CPU 회귀 | PASS: 106 repo tests + 6 encounter geometry tests + map 검사 | GPU physics 미실행 |
| `run_20261212T144134432074Z_jeong-xps_issue_022_nav_handoff_a87686e6` | domain 156, ROS/overlay source 후 smoke | unit 106 passed; smoke FAIL | 기본 `~/.ros/log` 쓰기 불가 |
| `run_20261212T144232748054Z_jeong-xps_issue_022_nav_handoff_562ea36d` | ROS log 경로 `/tmp`, isolated DDS | unit 106 passed; smoke FAIL | 임시 XML 프로토콜 값 오류 및 sandbox UDP 제한 |
| `run_20261212T144414268533Z_jeong-xps_issue_022_nav_handoff_ea6ff757` | rebuilt overlay, domain 156, localhost-only | PASS: unit 106, fake scenario SUCCESS, wall 152.822s | fake only; physics/GPU 미실행 |
| `run_20261212T144727639574Z_jeong-xps_issue_022_nav_handoff_d845f457` | `colcon build --symlink-install` | PASS: 12 packages, 10.7s; 3 package prefix 확인 | setuptools의 pytest-repeat warning은 있었으나 exit 0 |

재현 스크립트는 `tools/experiment/check_location_footprints.py`다. 가정한 1.2m×1.0m 회전 footprint를 0.025m 간격으로 표본화했다. 정적 occupancy 결과는 전체 경로, 동적 장애물 및 실제 안전을 증명하지 않는다. 실제 주행/양보는 GPU_VALIDATION_PENDING이다.

12/12 issue #22 원본 로그는 GPU PC 로컬 `/tmp/repair-issue22.1k1gJY/runs`에만 있다고 기존 자료에 기록돼 있다. 현재 호스트에서 접근할 수 없어 원본은 NOT RECOVERABLE in this session. 기존 보고의 Nav2 접근 오차 0.01193m/0.01218m와 중심 간격 2.955m는 보고된 값이고, 상위 MoveTo는 정차 timeout으로 abort되어 성공이 아니다.

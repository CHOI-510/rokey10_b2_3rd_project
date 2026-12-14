# #37 관제와 #36 Isaac 연결 인수인계

기준 main dd8254e1ead389206d550f3731aa695adfd0bef5, 원격 refs/pull/36/head bf4249d9bf7d9a331d5a7062804cc51ec9352a78. #36의 coop_bumper_demo.py, run_case.sh, coop_items.yaml을 읽어 비교했다.

| 계약 | #37 관제 / Fake | #36 CLI·JSON 및 후속 변경 |
| --- | --- | --- |
| 작업·로봇 ID | Goal의 task_id, leader_id, follower_id | 래퍼가 COOP_RUN_ID UUID를 생성하고 같은 run_id의 result.json을 검사한다. CAD 메타데이터는 Leader robot1, Follower robot2 고정. 작업 ID·goal UUID·실행 UUID를 연결하고, 미지원 쌍·순서를 수락 전에 거절해야 한다. |
| 장소 | pickup_location, receiving_location 및 두 홈은 map의 장소 키. 예시 stock (-16.5, 5.8) m 및 lift_1_tray (2.694, 5.569) m | CLI의 --station-xy / --station-yaw-deg 기본값은 (-14.20, -5.33) m, 90°, --place-xy / --place-yaw-deg 기본값은 (-11.00, -4.85) m, 72°다. map→world 변환, 두 거치대 및 두 홈 자세를 검증하고 명시적으로 매핑한다. |
| 진행 | 집결 → 운반 → 안착 → 퇴각 → 복귀. 실패·취소는 STOPPING | 내부 접근·운반·안착 단계와 트레이스가 있다. 실시간 ROS 피드백과 두 홈 복귀 판정을 추가해야 한다. |
| 결과 | 두 로봇 정지가 모두 확인된 종결 결과만 예약을 해제한다. 성공에는 SUCCEEDED, success, returned_home이 필요하고, 재고 복원에는 stock_at_pickup 확인이 필요하다. | verdict/reason, place_metrics.placed_ok와 both_bases_retreated는 진단 자료다. pick_lift 모드도 PASS가 될 수 있다. 양쪽 베이스·팔 정지, 하중 안전, 제어권 반환, 홈 복귀, 픽업 재고는 확인할 수 없다. |
| 취소·정지 | 작업 취소·비상정지는 액션 취소를 요청한다. 확인이 없으면 단절·타임아웃·종결 후에도 예약과 배정을 보유한다. | SIGTERM·래퍼 타임아웃은 실행 중단 수단이다. wheel_zero_targets_sent는 목표값 쓰기 결과다. 독립적인 두 로봇 정지 관측과 팔·하중 안전, 제어권 반환 확인이 필요하다. |

#36은 임시 USD에 두 로봇을 복제·배치하고 ROS 그래프를 제거하는 독립 데모다. 실행 중인 관제 로봇의 제어권 인계가 필요하다. 복귀하지 않은 실패의 경우 현재 액션은 정지 위치를 전달하지 않으므로, 중단 위치 점유를 관제로 인계하고 재배정 안전성을 확인하거나 알려진 안전 위치까지 회수한 뒤 제어권을 넘긴다.

## CPU/Fake 연결부와 재현

isaac_cooperative_report.py는 현재 JSON의 실행 ID, 판정, 종료 코드를 진단 메시지에 반영한다. 성공·정지·복귀·재고 플래그는 모두 거짓이다. Fake의 legacy_isaac_report 모드에서는 CLI 종료 0·PASS, 안착 플래그, 양쪽 바퀴 0 목표 쓰기를 종결 결과로 재현한다. 액션 계약, reservations, 협동 기본 비활성은 유지했다.

Ubuntu ROS Jazzy / Python 3.12, localhost 도메인 137, 기존 ROS_HOME. 인터페이스 소스가 #37과 동일함을 확인해 기존 빌드의 repair_interfaces만 재사용했고, 관제·공통·DB 코드는 이번 worktree에서 읽었다.

```bash
source /opt/ros/jazzy/setup.bash
interfaces=/tmp/coop-control-jazzy/install/repair_interfaces
export PYTHONPATH="$PWD/repair_control:$PWD/repair_common:$PWD/repair_database:$interfaces/lib/python3.12/site-packages:$PYTHONPATH"
export LD_LIBRARY_PATH="$interfaces/lib:$LD_LIBRARY_PATH"
export REPAIR_CONFIG_DIR="$PWD/repair_common/config" ROS_DOMAIN_ID=137 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
./test.sh
python3 tools/experiment/record_run.py run --output /tmp/coop-isaac-handoff-runs --experiment isaac_handoff_ros -- python3 tools/experiment/check_cooperative_transport.py
python3 tools/experiment/record_run.py run --output /tmp/coop-isaac-handoff-runs --experiment isaac_handoff_missing_stop -- python3 tools/experiment/check_cooperative_transport.py --missing-stop-only
git diff --check
```

## GPU 검증 후 첫 E2E

1. 검증된 #36 SHA와 Isaac/USD/범퍼 에셋 경로·해시, ROS 도메인, 지원 역할, map→world 변환, 거치대·홈 자세, 정지 기준·관측 시간을 고정한다. 관제 300 s, CLI 320 s, 래퍼 360 s 기본 타임아웃을 통합 계약에 맞춘다.
2. 기존 로봇의 베이스·팔 제어권을 넘겨받는 어댑터를 /cooperative_transport에 연결한다. 관제 협동 옵션을 활성화하고 `ros2 run repair_control cli request front_bumper --workplace lift_1 --robots robot1,robot2`를 실행한다.
3. 작업·goal ID, 역할, 예약, 일반 MoveTo 0건, 진행 피드백, 안착·퇴각·복귀, 두 대 정지 및 제어권 반환을 관측한다. 종결 SUCCESS와 DB 결과, 예약 해제와 재배정을 확인한다.
4. 별도 실행에서 운반 중 취소 및 한쪽 고장을 주입한다. 양쪽 정지 요청과 독립 관측을 확인한다. 단절 또는 한쪽 확인 누락 동안 구역과 배정을 보유하고, 양쪽 확인 이후에만 종료 결과, 최종 점유, 재고와 예약을 정리하는지 확인한다.

실제 제어권 인계, 안착·퇴각·복귀, 물리 정지 시간·거리·속도, 중간 정지 위치 복구는 미검증이다. 스크린샷과 물리 측정은 N/A다.

## 검증 결과

| Run ID | 종료 코드 | 벽시계 경과 (s) | 결과 |
| --- | ---: | ---: | --- |
| [run_20261214T033841593018Z_jeong-xps_isaac_handoff_missing_stop_5533c00f](run_20261214T033841593018Z_jeong-xps_isaac_handoff_missing_stop_5533c00f/metadata.json) | 0 | 5.865 | 1개 통과. 종료 0/PASS·양쪽 0 목표 기록을 담은 결과에도 작업·재고 차감·예약·배정 유지, 소환과 재배정 거절. |
| [run_20261214T033806383815Z_jeong-xps_isaac_handoff_ros_da41da47](run_20261214T033806383815Z_jeong-xps_isaac_handoff_ros_da41da47/metadata.json) | 0 | 33.853 | 기존 ROS Fake 7개 통과. 정상·실패·취소·지연·비상정지·단일 공구 및 단절을 재현했다. |
| [run_20261214T033740558467Z_jeong-xps_isaac_handoff_unit_0154d424](run_20261214T033740558467Z_jeong-xps_isaac_handoff_unit_0154d424/metadata.json) | 0 | 22.286 | 112개 통과 (18.30 s). |

각 ROS 검사 시간은 단조 벽시계로 한 번씩 측정했다. 원본 로그, DB, 설정과 작업 diff는 기록 호스트의 /tmp/coop-isaac-handoff-runs (총 1,159,038 바이트)에 있다. 공유 저장소가 아닌 로컬 경로다.

# 범퍼 협동 운반 관제 검증

## 범위와 기존 흐름

main 기준은 `f5ebecaf6837577ba3c95032d1f00b52620db7fe`이다. 일반 요청은 `control_node.py`에서 작업장을 확인한 뒤 `allocator.py`로 품목당 로봇 한 대를 고른다. 작업 등록과 재고 출고는 한 SQLite 트랜잭션이다. `scenario_fsm.py`는 로봇별 운반을 병렬 실행하고 정비 완료 후 회수한다. `move_backend.py`의 기본값인 `reservations`는 장소를 예약한 뒤 기존 `/<robot>/move_to`에 좌표를 보낸다. 집기·놓기는 `/<robot>/pick_place`가 담당한다. 일반 작업의 취소는 해당 로봇의 액션을 취소한 뒤 복귀를 시도하며 비상정지는 기존 액션과 장비를 정지시킨다.

## 협동 작업

- `/work/request`에서 `front_bumper` 한 개를 단독으로 요청한다. `robot_ids`의 순서는 Leader, Follower이며 빈 값은 자동 배정이다. 다른 품목과 섞거나 범퍼를 여러 개 요청하면 거절한다.
- 관제 잠금 아래 배정 가능한 두 대를 고르고 픽업, 수령할 작업장, 관련 장비 구역과 복귀 지점을 잡는다. 이후 작업과 재고 차감을 함께 기록한다. 두 대가 가용하지 않거나 구역 예약이 충돌하면 DB와 재고를 변경하지 않는다.
- `/cooperative_transport`의 `repair_interfaces/action/CooperativeTransport`에 작업 ID, 두 로봇 ID, 픽업·수령·복귀 장소를 전달한다. **배정 → 집결 → 협동 운반 → 안착 확인 → 양쪽 퇴각 → 두 대 복귀** 순서로 실행기 피드백을 관제 작업 상태에 표시한다. 로봇 두 대에 같은 작업 ID를 유지해 소환과 일반 배정을 막는다. 협동 시나리오는 기존 `MoveTo`와 `PickPlace`를 호출하지 않는다.
- 실패 시 실행기가 두 로봇의 정지를 요청한다. 취소와 비상정지에서 관제는 협동 액션을 취소하며 비상정지 해제 후에도 취소 요청을 유지한다. 정지 대기 중에는 구역 예약과 두 로봇의 작업 ID를 보존한다. 양쪽 정지가 담긴 종결 결과 뒤 작업 종료 기록과 예약 정리를 수행한다. 양쪽 정지 응답 전에 시간이 초과되면 정지 미확인 상태로 계속 보유한다. 늦게 온 확인으로 정리할 수 있다. 실행기 단절로 종결 결과를 잃으면 보유 상태를 유지한다.
- 픽업 지점에 범퍼가 남았다는 실행기 확인이 있거나 실행 전에 취소·거절이 확정되면 재고를 복원한다. 확인할 수 없는 재고는 차감 상태로 둔다. 같은 DB에 미완료 협동 작업이 남은 경우 관제 재시작 시 자동 취소나 재배정으로 넘어가지 않고 초기화를 중단한다.

## 재현

아래 명령은 저장소 루트에서 실행한다. 기존 `ROS_HOME`을 사용한다. 전용 overlay, DB, ROS 로그는 `/tmp/coop-control-jazzy`의 실행 폴더에 남긴다.

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=137 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
run_root=/tmp/coop-control-jazzy

colcon --log-base "$run_root/log" build --base-paths repair_* \
  --packages-up-to repair_bringup --build-base "$run_root/build" --install-base "$run_root/install"
source "$run_root/install/local_setup.bash"
./test.sh
python3 tools/experiment/record_run.py run --output "$run_root/runs" \
  --experiment coop_t001 -- tools/experiment/run_cooperative_smoke.sh
python3 tools/experiment/record_run.py run --output "$run_root/runs" \
  --experiment coop_ros --x wall_s --y passed -- bash -c \
  'export ROS_LOG_DIR="$EXPERIMENT_RUN_DIR/ros"; python3 tools/experiment/check_cooperative_transport.py'
git diff --check
```

Fake 실행기를 직접 체험하려면 같은 overlay와 도메인에서 `ros2 launch repair_bringup fake_all.launch.py gui:=false cooperative_transport:=true db_path:=/tmp/coop-control-jazzy/manual-fake.db`로 실행한다. 별도 터미널에서 `ros2 run repair_control cli request front_bumper --robots robot1,robot2`로 접수한다.

## 측정 한계와 Isaac 후속 작업

Fake는 ROS 액션과 관제 소유권을 검증하는 시간 기반 실행기다. 집결, 운반, 안착, 퇴각, 복귀 중 물리 명령을 발행하지 않는다. 위치, 속도, 하중, 접촉력, 실제 정지 거리·지연과 물리 충돌은 미측정이다. 스크린샷과 시뮬레이션 시각은 N/A다. 실행기 단절 후 운영자 복구 절차는 후속 작업이다.

Isaac 어댑터는 실제 픽업·수령 장소와 집결·퇴각 자세를 매핑하고, 동일 액션에서 두 로봇의 베이스와 팔 제어권을 획득해야 한다. 결합 주행과 안착 검증, 연결 상실 시 실행기 측 정지, 로봇별 정지·팔 상태 및 하중 안전 확인, 중단 위치를 관제로 인계하는 절차를 구현해야 한다. 단절·재시작 시 정지 결과를 복구하는 프로토콜과 운영자 해제 절차도 필요하다.

## 실행 결과

| Run ID 및 메타데이터 | 종료 코드 | 벽시계 경과 (s) | 관측 |
| --- | ---: | ---: | --- |
| [run_20261214T014917287065Z_jeong-xps_coop_build_b161a3ac](run_20261214T014917287065Z_jeong-xps_coop_build_b161a3ac/metadata.json) | 0 | 78.106 | 초기 Jazzy 빌드 11개 패키지 성공. 이 실행의 설정 스냅샷은 새 액션 정의만 포함한다. |
| [run_20261214T015217736639Z_jeong-xps_coop_build_aa6825ef](run_20261214T015217736639Z_jeong-xps_coop_build_aa6825ef/metadata.json) | 0 | 55.956 | Jazzy 전체 overlay의 11개 패키지 성공. |
| [run_20261214T015441290010Z_jeong-xps_coop_build_98fc91c4](run_20261214T015441290010Z_jeong-xps_coop_build_98fc91c4/metadata.json) | 0 | 5.081 | 최종 관제 설정 검증 변경으로 repair_control을 다시 빌드했다. |
| [run_20261214T015448938046Z_jeong-xps_coop_diff_e9122cf2](run_20261214T015448938046Z_jeong-xps_coop_diff_e9122cf2/metadata.json) | 0 | 0.493 | git diff --check 종료 0. |
| [run_20261214T015533848811Z_jeong-xps_coop_ros_67a2a268](run_20261214T015533848811Z_jeong-xps_coop_ros_67a2a268/metadata.json) | 1 | 28.828 | 단절을 제외한 6개 사례 통과. 프로세스를 종료했으나 기존 시험의 15초 관측창 안에 DDS 단절 또는 정지 응답 시간 초과를 확인하지 못했다. |
| [run_20261214T015638430159Z_jeong-xps_coop_ros_af7f5c7d](run_20261214T015638430159Z_jeong-xps_coop_ros_af7f5c7d/metadata.json) | 0 | 33.810 | ROS 서비스·액션을 통해 가용 로봇 부족과 중복, 성공, 한쪽 실패, 취소와 정지 지연, 비상정지, 단일 공구, 실행기 강제 종료를 검증했다. DDS 연결 단절을 관측한 뒤 양쪽 예약과 배정을 유지했다. |
| [run_20261214T015039723538Z_jeong-xps_coop_t001_e202c4df](run_20261214T015039723538Z_jeong-xps_coop_t001_e202c4df/metadata.json) | 1 | 8.474 | 샌드박스가 DDS 소켓 생성을 차단했다. CLI 종료 1, SQLite 결과 미생성. 추적 파일 diff를 기록했고 신규 파일 diff는 이 실행에서 미기록이다. |
| [run_20261214T015317315517Z_jeong-xps_coop_t001_18284e60](run_20261214T015317315517Z_jeong-xps_coop_t001_18284e60/metadata.json) | 0 | 134.335 | 기존 CLI smoke 종료 0. SQLite에 T001 SUCCESS가 저장되었고 Fake launch의 10개 노드가 정상 종료했다. |
| [run_20261214T015141865172Z_jeong-xps_coop_unit_5451348f](run_20261214T015141865172Z_jeong-xps_coop_unit_5451348f/metadata.json) | 1 | 22.483 | 103개 통과, 4개 실패. 재고 전체 맵을 고정한 기존 테스트에 신규 범퍼 품목이 추가되어 기대값과 달랐다. 추적 파일 diff를 기록했고 신규 파일 diff는 이 실행에서 미기록이다. |
| [run_20261214T015251938802Z_jeong-xps_coop_unit_0d9e3914](run_20261214T015251938802Z_jeong-xps_coop_unit_0d9e3914/metadata.json) | 0 | 21.991 | 기존 도구 흐름이 범퍼 재고를 바꾸지 않는다는 기대값을 추가한 뒤 107개 통과. |

협동 프로브는 검사마다 `time.monotonic()`으로 벽시계 경과를 1회 측정했다. CSV의 `passed`는 검사 통과 시 1, 실패 시 0이다. 관제의 정지 대기 한계 0.7초와 Fake Follower 지연 1.5초를 분리해 설정하고, 그 사이에는 재배정이 거절되며 양쪽 확인 후 재배정됨을 검사했다.

재실행에서는 DDS 임대 또는 관제 실행·정지 타임아웃을 관측할 수 있도록 실행 한계를 15초에서 30초로, 단절 관측창을 15초에서 40초로 늘렸다. Fake 프로세스 강제 종료와 정지 미확인 상태를 검사하는 기준은 동일하다.

원본 stdout/stderr, launch 로그, DB와 설정 스냅샷·diff는 기록 호스트의 `/tmp/coop-control-jazzy/runs`에 있다. 전체 실행 파일 합계는 3,698,115바이트다. 기록 호스트에서 메타데이터의 `storage` 경로로 열람할 수 있으며, 이 경로는 공유 스토리지가 아니다.

- [최종 협동 사례별 관측 CSV](run_20261214T015638430159Z_jeong-xps_coop_ros_af7f5c7d/measurements.csv)
- [최종 협동 사례별 관측 그래프](run_20261214T015638430159Z_jeong-xps_coop_ros_af7f5c7d/figures/measurements.svg)
- [첫 단절 시험의 실패 표본 포함 CSV](run_20261214T015533848811Z_jeong-xps_coop_ros_67a2a268/measurements.csv)

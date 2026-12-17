# V2 운영 launch 검증

## 목적과 조건

#113, #117, #119, #120 통합으로 추가된 launch 인자, 토픽 분리, 감속 우선순위 및 설치 진입점을 확인했다. Jazzy에서 CPU 단위 시험, 실제 DDS 라이프사이클 확인을 분리했다. 기준 커밋은 `6c3f990`이며 실행 시 작업 트리에 변경이 있었다. Python 3.12.3, Nav2 Collision Monitor 1.3.14, vision_msgs 4.1.1, cv_bridge 4.1.0을 사용했다.

## 실행별 결과

| Run ID | 결과와 조건 |
| --- | --- |
| `run_20261216T164126060465Z_jeong-xps_v2_navigation_launch_f4ddcebf` | 첫 CPU 실행에서 7개 통과, 2개 실패. 기존 overlay의 repair_common에 `nav_profile`이 없었고, 모의 시험이 회피 제어권을 반환하기 전에 일반 명령 차단 원인을 검사했다. |
| `run_20261216T164146695979Z_jeong-xps_v2_navigation_launch_062fa97c` | 현재 repair_common을 포함해 4개 패키지를 빌드했다. 시험에서 회피 제어권을 반환한 뒤 센서 만료를 검사했다. 변경 범위 테스트 9개 통과(1.06 s, 벽시계). 설치된 launch 3종의 `--show-args`, Isaac Python 진입점의 `--help`, 검출기 설치 및 누락 모델 오류를 확인했다. |
| `run_20261216T164220684186Z_jeong-xps_v2_navigation_launch_9cc5771b` | 실제 Jazzy 노드 생성까지 확인했다. 샌드박스의 UDP 소켓 제한으로 로컬 DDS 서비스 검색이 8 s(벽시계)에 만료됐다. |
| `run_20261216T164545632814Z_jeong-xps_v2_navigation_launch_09ba1f6d` | 동일한 모니터 설정과 호출을 로컬 DDS 소켓 허용 환경에서 실행했다. Configure 및 Activate 성공. `/robot1`에 전용 속도·상태 발행과 scan·TF 구독이 연결됐다. 최종 속도와 일반 모니터 상태 토픽에 전용 모니터의 발행자는 없었다. |

합성 입력에 대한 명령 속도 0.40 → 0.20 m/s, 회피 명령 0.10 → 0.05 m/s, 정지 0 m/s를 메시지 값으로 비교했다. 기존 36개 시험은 재실행 범위에서 제외했다. Isaac, 실제 MoveTo, 물리 이동 거리·시간, 정지 거리, 실측 D455 동기화 및 가중치 추론은 **NOT TESTED**다. 물리 측정값은 N/A다.

## 재현과 원본 증거

저장소 루트에서 실행한다. CPU 검증에 사용할 기존 ROS 설치의 경로를 `REPAIR_TEST_UNDERLAY`로 전달한다. 실제 모니터 확인에는 로컬 DDS 서비스 통신과 쓰기 가능한 ROS 로그 경로가 필요하다.

```bash
source /opt/ros/jazzy/setup.bash
export REPAIR_TEST_UNDERLAY=/absolute/path/to/v2/install
export ROS_LOG_DIR=/tmp/v2-navigation-monitor-ros
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=136

python3 tools/experiment/record_run.py run --output /tmp/v2-navigation-validation \
  --experiment v2_navigation_launch --issue '#113 #117 #119 #120' \
  --config robotics/repair_navigation/params/escape_collision_monitor.yaml \
  --config robotics/repair_navigation/params/nav2_params.yaml \
  --config robotics/repair_navigation/params/robot1_wheel_kinematics_lateral_validation.yaml \
  --config isaacpjt/repair_shop/config/robot1_sensor_input_initial.yaml \
  -- bash experiments/v2_navigation_launch/verify.sh

python3 tools/experiment/record_run.py run --output /tmp/v2-navigation-validation \
  --experiment v2_navigation_launch --issue '#113' \
  --config robotics/repair_navigation/params/escape_collision_monitor.yaml \
  -- python3 experiments/v2_navigation_launch/verify_monitor.py
```

`jeong-xps`의 로컬 `/tmp/v2-navigation-validation/v2_navigation_launch/<Run ID>/`에 원본 로그, 환경, 검토한 설정 스냅샷, 자원 CSV 및 그래프를 보존했다. CPU 빌드의 코드 변경 근거는 각 CPU Run의 `config/working-tree.diff`, 단독 모니터의 설정 변경 근거는 각 모니터 Run의 `config/escape-monitor.diff`에 있다. 저장 크기는 각 `metadata.json`의 `bytes`이며 원본은 해당 호스트의 경로에서 열 수 있다. 이 디렉터리에는 Run별 메타데이터와 요약을 포함했다.

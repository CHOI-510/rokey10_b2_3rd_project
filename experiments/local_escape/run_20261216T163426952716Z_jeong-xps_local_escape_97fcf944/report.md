# V2 Robot1 로컬 회피 연동 점검

## 목적과 조건

합성 센서 및 ROS 2 Jazzy DDS를 사용해 기존 MoveTo 취소 경로를 확인하고, 모의 시험으로 회피 명령 허가와 Nav2 제어권 인계 순서를 검증했다. 실제 ROS 노드를 `/robot1`에서 회피 모드로 생성해 토픽과 게이트 및 Nav2 클라이언트의 연결을 확인했다. 테스트 몸체 경계는 설정 검증용 값이다. Git 기준은 `integration/v2-navigation`의 `6010273`이며 실행 시 작업 트리에 변경이 있었다.

## 결과

- pytest 36개 통과. 회피 허가가 유효하고 모니터 출력이 일치할 때만 전달됐다. 0 명령과 종료 시 허가가 삭제됐고, 회피 중 공구상자 주행권 요청이 거절됐다.
- 모의 Nav2 인계에서 기존 목표의 종료를 확인한 뒤 재탐색을 호출했다. 같은 목적지의 새 목표가 수락된 뒤 일반 주행을 다시 허용했다.
- DDS 벤치에서는 IMU 중단 뒤 벽시계 기준 0.8초 이상 동안 입력 명령 81개를 보냈다. 최종 출력은 0 명령 155개와 비영점 명령 0개였다. MoveTo가 중단됐고, Nav2 취소가 전달됐으며, 센서가 복구된 뒤 이전 목표가 재가동되지 않았다. 명령 건수는 벤치의 ROS 토픽 콜백에서 집계했다.
- 실제 `MoveToServer`를 생성해 일반 및 회피 토픽과 공유 게이트를 확인했다. 두 모니터 연결이 없을 때 회피 모드의 접근 진입 검사가 중단됐다.

## 이전 실행과 제한

| Run ID | 결과 |
| --- | --- |
| `run_20261216T163253498356Z_jeong-xps_local_escape_fba171ff` | 당시 단위 시험 35개 통과. DDS 초기화가 읽기 전용 ROS 로그 경로에서 실패했다. |
| `run_20261216T163338019295Z_jeong-xps_local_escape_85eb5fe7` | 인계 시험에서 ROS ActionClient를 모의 객체로 교체한 뒤 다시 실행했다. 수정 전 결과는 35개 통과, 1개 실패였다. |
| `run_20261216T163406856432Z_jeong-xps_local_escape_a2710445` | 단위 시험 36개 통과. DDS 시험이 예전 MoveTo 인터페이스의 `mode` 필드 부재로 시간 초과했다. |
| `run_20261216T163426952716Z_jeong-xps_local_escape_97fcf944` | 소스와 동일한 MoveTo 정의의 설치본을 사용해 세 검증을 완료했다. |

기본 `robot.launch.py`로는 전용 `escape_collision_monitor`가 시작되지 않는다. 독립 실행을 검증하려면 일반 모니터의 `collision_monitor_state`와 전용 모니터의 `cmd_vel_escape_monitored`를 연결한 실제 Nav2 구성이 필요하다. 활성화된 두 모니터를 통한 장애물 감지와 우회, Planner/Costmap 왕복, Isaac 및 실기 동작은 NOT TESTED다. 제동 거리(m), 인계 지연(ms), 물리 이동 시간(s), 센서 커버리지는 N/A다.

## 재현 및 증거

저장소 루트에서 Jazzy와 현재 `repair_interfaces/action/MoveTo.action`에 맞는 빌드 환경을 소싱한 뒤 실행한다. 이 호스트에서는 `/home/eunjeong/3rd_project_ws/install/repair_interfaces/share/repair_interfaces/local_setup.bash`를 사용했다.

```bash
source /opt/ros/jazzy/setup.bash
source /home/eunjeong/3rd_project_ws/install/repair_interfaces/share/repair_interfaces/local_setup.bash
export PYTHONPATH="robotics/repair_navigation:repair_common:${PYTHONPATH:-}"
export ROS_DOMAIN_ID=137 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_LOG_DIR=/tmp/v2-escape-validation/ros
bash experiments/local_escape/run_20261216T163426952716Z_jeong-xps_local_escape_97fcf944/verify.sh
```

원본 stdout/stderr, 자원 CSV, 설정 스냅샷과 diff는 현재 호스트의 `/tmp/v2-escape-validation/local_escape/` 아래 각 Run ID 디렉터리에 있다. 호스트 로컬 경로에서 열 수 있다. 실행 정보와 종료 코드는 [metadata.json](metadata.json) 및 [summary.json](summary.json)에 있다.

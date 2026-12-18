# 2대 PC Timeline 초기화 검증

기준은 `integration/final-demo-verified`의 `5ceb63f534ccdb22448449fdf71688474055a3bd`와 Timeline 수정본이다. Jeong XPS에서 Python 3.12.3과 ROS Jazzy overlay를 사용했다. 기존 로컬 배치 및 장비 설정은 실행 전 상태를 유지했다.

| Run ID | 결과 | 조건 및 진단 |
| --- | --- | --- |
| `run_20261218T045744105190Z_jeong-xps_timeline_reset_two_230b02a9` | FAIL · 41 통과, 3 실패, 종료 1 | LaunchContext가 읽기 전용 사용자 ROS 로그 경로에 쓰려다 실패했다. 테스트 실패로 py_compile에 도달하지 않았다. |
| `run_20261218T045809306007Z_jeong-xps_timeline_reset_two_1b332ca7` | PASS · 44 통과, py_compile 통과, 종료 0 | LaunchContext 로그를 pytest 임시 경로에 기록했다. two/three 분산 핸드셰이크는 모의 실행했으며 위상 전이와 DB 초기화 호출을 확인했다. solo/two/three Isaac 단독 launch 구성을 생성하고 기존 배치 및 DB 테스트를 실행했다. |

저장소 루트에서 다음 명령으로 재현한다.

```bash
export ROS_DOMAIN_ID=141
export REPAIR_CONFIG_DIR="$PWD/repair_common/config"
source /opt/ros/jazzy/setup.bash
source .v2-build/install/local_setup.bash
python3 -m pytest -q experiments/timeline_reset/check_two.py \
  repair_common/test/test_deploy.py operations/repair_database/test/test_db.py
python3 -m py_compile tools/system_v2/run.py tools/system_v2/demo_distributed.py \
  repair_bringup/launch/up.launch.py
```

설정 스냅샷, 소스 diff, 원본 stdout/stderr 및 자원 샘플은 XPS 로컬 `/tmp/repair-timeline-runs/timeline_reset_two/<Run ID>/`에 있다. 해당 호스트에서 `logs/stdout-stderr.log`를 읽을 수 있다. 원본 로그는 순서대로 6,057 B와 129 B다. Run별 메타데이터와 요약은 이 디렉터리에 있다.

실제 DDS 연결, Isaac 물리, Nav2·팔 동작, 운영 DB 및 전체 회귀는 NOT TESTED다. 물리 측정값과 시뮬레이션 시간은 N/A다.

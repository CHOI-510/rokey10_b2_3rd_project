# #113 선택 인자 전달 확인

Draft #112의 `313a71d` 위에서 기존 스캔 보정·정차 복구·설정 파일 선택 경로를 확인했다. 실제 프로세스 실행과 ROS 노드 생성은 대체했다. CPU에서 Python 3.12.3과 ROS Jazzy의 Launch 객체를 사용했다.

| Run ID | 결과 |
| --- | --- |
| `run_20261216T175544916552Z_jeong-xps_v2_scan_args_a5869ebb` | 1개 통과, 2개 실패. Launch 로그가 읽기 전용 홈 디렉터리를 사용해 컨텍스트 생성에 실패했다. |
| `run_20261216T175558967526Z_jeong-xps_v2_scan_args_8a6a4505` | 3개 통과, 21개 선택 제외(0.49 s, 벽시계). 로그 경로를 Run 디렉터리로 지정했다. |

기본 CLI에서 baseline MPPI와 Drive Gate 경로, 회피 비활성을 확인했다. 선택 실행에서 `system → up.launch.py → robot.launch.py` 인자 네 개가 전달됐고, 사용자 Nav2 파일이 `anticipatory`보다 우선했다. MoveTo 파라미터 파일과 launch의 정차 복구 설정을 확인했으며, 사용자 Nav2 파일에서 LiDAR 소스 타임아웃을 0으로 지정하면 실행 전에 거부됐다. DDS, Isaac, 주행, 전체 테스트는 NOT TESTED이며 물리 측정값은 N/A다.

## 재현과 증거

```bash
source /opt/ros/jazzy/setup.bash
export ROS_LOG_DIR=/tmp/v2-scan-args-ros
export PYTHONPATH="$PWD/repair_common:$PWD/robotics/repair_navigation:${PYTHONPATH:-}"
python3 -m pytest -q repair_bringup/test/test_spawn_bringup.py \
  -k 'system_scan_recovery_arguments or custom_nav2_parameters_require_live_lidar_stop'
```

원본 로그와 자원 CSV, 설정 스냅샷과 변경 diff는 `jeong-xps`의 로컬 `/tmp/v2-scan-args-validation/v2_scan_args/<Run ID>/`에 있다. 상세 파일은 `logs/stdout-stderr.log`, `config/`, `config/working-tree.diff`이며 파일 크기와 명령은 각 Run의 메타데이터에 기록했다.

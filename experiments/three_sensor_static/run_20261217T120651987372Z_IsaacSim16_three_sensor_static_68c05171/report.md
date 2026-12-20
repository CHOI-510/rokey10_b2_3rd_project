# 세 로봇 센서 정지 상태 확인

- 목적: robot3의 기존 설정과 형상 보호 범위를 확인하고 세 로봇의 센서 및 주행 파라미터를 비교한다.
- 조건: Isaac Sim 물리, ROS Jazzy/FastDDS, 도메인 138, robot1·2·3 동시 활성, 작업자 보행 중지, 관제 DB·팔 작업 미사용. 세 로봇 모두 정지 상태다. robot3 Local Escape는 비활성화했다.
- 가설: 기존 공통 주행 파일이 세 namespace에 적용되고 센서 토픽을 수신한다. 측정 Run 종료 0, 실제 결과는 아래와 같다.
- 결과: 세 로봇 모두 IMU, wheel_states, scan, LiDAR ICP odom, EKF filtered odom을 수신했고 Drive Gate ready였다. 세 controller의 vx_max 0.8, vx_min -0.25, vy_max 0.4, PathAngle weight 2.2, PreferForward weight 3.0, Nav2 xy tolerance 0.055는 일치했다. [관측 결과](observations.json).
- 이전 형상 증거: `tools/navigation/multi_robot_bounds.json`과 호스트 `/tmp/multi_robot_collision_bounds.log`에서 robot3 흡착 장치의 충돌 형상 x 최대 0.619938m다. 현재 `require_protected_body`의 x 최대는 0.52m다. 시각 형상 기록에는 비정상적으로 큰 상대 좌표도 포함돼 있으므로 전신·적재 형상이 완전히 측정됐다고 볼 수 없다. 로봇에 대한 안전 형상과 일반/회피 Collision Monitor 보호 영역, swept 영역의 정합성이 확인되기 전에는 기존 검사를 우회하지 않는다.
- 한계: robot3 Local Escape, 돌발 장애물 회피 및 재개, robot3 1m 주행·정밀 정차는 NOT TESTED. 세 로봇의 동시 기동은 세 로봇의 동시 주행 증거가 아니다. Drive Gate ready는 차체 전체 형상 검증을 뜻하지 않는다. 다중 Local Escape는 `authorize=lambda _sweep: True`를 사용해 로봇 사이 공유 공간 승인이 미해결이다. 사람 감속의 실제 인식·물리 성능과 실제 로봇은 NOT TESTED.
- 재현: 이 디렉터리의 `three_nav_check.sh`, `three_nav_probe.py`를 각각 같은 이름으로 `/tmp`에 복사한 후 [commands.sh](commands.sh)를 실행한다. 이 명령은 센서 정지 확인용이며 robot3 회피를 활성화하지 않는다.
- 증거: 원 stdout/stderr와 세 Nav2 로그, Isaac 로그 및 설정 스냅샷·dirty diff는 이 호스트의 `/tmp/three_nav_runs/three_sensor_static/run_20261217T120651987372Z_IsaacSim16_three_sensor_static_68c05171/`에 있다. 로컬 임시 저장소이며 다른 호스트에 공유되지 않는다. Git SHA·시간·종료 코드는 metadata 참조.

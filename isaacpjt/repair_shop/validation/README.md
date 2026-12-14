# #40 그리퍼 운반 검증

robot1은 공구정리대 `tool_rack`의 스패너 `wrench`, robot2는 부품창고 `stock`의 `drill`을 가져온다. 시험 장면과 관제 초기 재고에 각각 한 개를 배치한다. PICK은 #40 인식·파지·들기·유지를 실행한다. 물체를 쥔 채 접힘 자세와 Nav2 footprint를 확인한 뒤 성공을 반환한다. PLACE는 목적지에서 같은 물체를 내려놓고 팔 접힘과 안착을 확인한다.

## GPU 재현

`COBOT3_FRONT_ARM_USD`에 손목 D455가 있는 전방 장착 장면을 지정한다. 원본에서 생성하려면 Isaac Python으로 `tools/make_robot_layout_usd.py --src <원본> --dst <시험장면>`을 실행한다. `COBOT3_SEG13_ASSET`은 `drill.usda`가 있는 디렉터리다. 모든 터미널에서 ROS 도메인을 맞춘다.

    RUN=$(mktemp -d /tmp/pr40-held.XXXXXX)
    python3 isaacpjt/repair_shop/validation/pr40_config.py "$RUN/ros-config"
    export REPAIR_CONFIG_DIR="$RUN/ros-config"
    ROBOTS=robot1
    SPAWN=robot1
    isaacpjt/repair_shop/run_isaac.sh --robots "$SPAWN" --navigation-robots "$ROBOTS" --grasp-mode physics \
      --pr40-config isaacpjt/repair_shop/validation/pr40.yaml --pr40-output "$RUN/grasp" \
      --physics-lidar --play-on-start

별도 ROS 터미널에서 시험에 맞춰 같은 `RUN`, `ROBOTS`, `REPAIR_CONFIG_DIR`를 사용한다.

    ros2 launch repair_bringup pc_a.launch.py robots:="$ROBOTS" fake_manip:=false
    ros2 launch repair_bringup pc_b.launch.py robots:="$ROBOTS" move_backend:=reservations db_path:="$RUN/control.db"
    ros2 launch repair_bringup pc_c.launch.py use_fake:=true

PC C의 Fake Detect는 관제 요청 접수용이다. 파지 위치는 각 로봇의 D455 영상에서 #40이 구한다. 매 시험마다 새 출력 디렉터리와 DB로 재시작한다.

1. **스패너 단독**. 위 설정에서 `ros2 run repair_control cli request wrench --workplace lift_1 --robots robot1`을 실행한다.
2. **드릴 단독**. `SPAWN=robot1,robot2`와 `ROBOTS=robot2`로 시작한 뒤 `ros2 run repair_control cli request drill --workplace lift_2 --robots robot2`를 실행한다. robot1은 복제 원본이므로 장면에 있고 주차 상태로 둔다.
3. **두 대 동시**. `SPAWN=robot1,robot2`와 `ROBOTS=robot1,robot2`로 시작한 뒤 두 요청을 연달아 실행한다. `[pr40_grasp]` 로그를 로봇·명령 ID로 묶어 각 PICK/PLACE와 관제 결과를 대조한다. 중첩은 `min(종료) - max(시작)`으로 계산해 벽시계와 시뮬레이션 시간을 초 단위로 따로 기록한다.

각 시험에서 PICK 성공 직전 그리퍼와 팔 자세를 확인하고 주행 중 같은 물체가 유지되는지, PLACE 후 실제로 안착하는지 확인한다. 주행 중 파지·팔 자세 이상은 `carry_fault`로 기록되어 PLACE를 실패 처리한다. 주행 중 자동 정지는 연결되어 있지 않다.

CPU/Fake 결과는 실험 보고서에 기록한다. 실제 그립, 팔과 공구의 충돌 여유, 주행 중 유지, 두 대 물리 실행의 시간 중첩은 GPU 미검증이다.

CPU/Fake 133개 통과. [최종 실험 기록](../../../experiments/issue_040_held_grasp/run_20261214T045322122982Z_jeong-xps_issue_040_held_grasp_5191f2e7/report.md).

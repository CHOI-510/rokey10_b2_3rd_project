# 팀원별 시작점

| 담당 | 구현·수정 경계 | 실행 |
|---|---|---|
| 로봇팔 | isaacpjt/repair_shop/arm_skills/, toolbox_grasp/{runtime,precision,tray_insert}.py, Common manipulation 설정 | SKILL_CATALOG의 단계 YAML |
| 비전 | repair_vision/manipulation/detect_server.py, Common vision/models.yaml | ./run.sh vision --role manipulation |
| 주행 | repair_navigation/{move_to_server,drive_gate}.py, Common safety 설정 | ./run.sh navigation --robots 1 |
| 환경·에셋 | isaacpjt/assets/, Common assets.yaml·locations.yaml·robots/trays.yaml | ./run.sh check --usd |
| 관제·GUI/Web | repair_control/{control_node,task_manager,scenario_fsm,scenarios/}, applications/ | ./run.sh check --runtime --robots robot1 |

Common Registry와 ROS 인터페이스 변경은 통합 담당자가 검토한다. 관제에서 조작 알고리즘을 복제하지 않는다.

# ROS fake_all smoke — 관제 노드 충돌로 실패

## 조건 및 결과

- ROS 2 Jazzy, sourced workspace install, ROS_DOMAIN_ID=137, fresh test DB under `/tmp/repair_vehicle_inout_pr_smoke_20261214_0243`.
- `./test.sh --smoke` 안의 단위 테스트 106개는 통과. `ros2 run repair_control cli smoke --timeout 300`는 `배정 가능한 로봇 없음`으로 exit 1.
- fake launch 로그에는 새 `control_node`가 T001을 접수했다고 기록되나 CLI 응답은 거절이었다.
- 실행 후 ROS graph에서 기존 `/control_node`, Isaac equipment bridge, `/worker_gui`가 이미 실행 중이었다. 같은 ROS domain에서 fake_all을 별도로 실행해 서비스 이름이 충돌했을 가능성이 높다. 기존 사용자 프로세스는 종료하지 않았다.

## 판정 및 증거

- 차량 물리나 차량 경로는 이 smoke에서 실행되지 않음.
- launch 로그는 `/tmp/repair_vehicle_inout_pr_smoke_20261214_0243/repair_smoke_launch.log`에 로컬 보존 (4,653 bytes, Git 제외).
- 이 결과는 fake_all 단독 환경의 정상/실패를 판정할 수 없어 **환경 충돌로 인한 미판정**이다. 별도 ROS_DOMAIN_ID에서 재실행해야 한다.

# 2026-12-15 robot1 연속 왕복

최신 팀 기준 4c7f749에 미커밋 주행 개선을 적용했다. Isaac Sim 5.1 GUI, ROS 2 Jazzy, unified 장면, robot1, 도메인 138, rmw_fastrtps_cpp에서 검증했다.

charge_A → lift_1_wait → charge_A 1회에서 GT 누적 경로는 재접근을 포함해 44.26m였다. 두 목적지에서 첫 접근은 Scan Refinement 대응점 부족으로 중단됐고, 별도 LiDAR 재정렬 후 MoveTo가 정상 종료됐다. 연속 1 sim s의 GT 32개 표본에서 최대 오차는 lift_1_wait 8.79cm / 0.013°, charge_A 9.45cm / 0.19°였다. 주행 중 노드 교체나 재시작은 없었다.

[Run ID별 측정값, 시각, 종료 코드 및 정합률](metrics.csv) · [재현 명령](../../tools/experiment/sensor_round_trip/README.md)

원본 CSV와 로그(총 약 13 MiB)는 실행 장비의 로컬 실험 디렉터리에 보관했다. 원본이 필요한 리뷰어는 Run ID로 실행 담당자에게 요청할 수 있다. 실로봇·협동 운반·전체 회귀·smoke는 이번 기록에서 NOT TESTED다.

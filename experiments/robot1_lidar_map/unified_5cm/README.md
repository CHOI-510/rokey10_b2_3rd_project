# Unified 장면 5 cm 지도 갱신과 Robot1 시험

기준 커밋 75e7dc5의 feat-sensor-validation 작업 트리에서 검증했다. ROS_DOMAIN_ID=138, ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST, RMW_IMPLEMENTATION=rmw_fastrtps_cpp다. UTC+09 시각의 실행 시작·종료, 설정, 원시 로그와 SQLite bag은 아래 로컬 실행 디렉터리에 있다.

- 지도 추출 `collision-final.JGR3xY`. PhysX 레이저 높이 0.5979 m의 5 cm 단면을 AMCL에 제공한다. 높이 0.05–1.50 m의 충돌 투영 및 바닥 외부를 Nav2 global static layer와 RMF 검사에 제공한다. 레이저 지도 점유 셀 중 충돌 지도에서 자유로 표시된 셀은 0개였다.
- 정지 수집 `capture.ss6Ov0`. Unified 시작, 두 지도 발행, ICP/EKF/AMCL 및 Collision Monitor 활성화를 확인했다. 652개 중 동일 시각으로 쌍을 구성한 641개 스캔, 투영당 193,582점이다. 8 cm 이내 비율은 AMCL·GT 모두 100.00%, GT의 기록된 기준 대비 +99.01%p다. 중앙값은 AMCL 0.0500 m, GT 0.0500 m다. 점유 셀 경계 기준의 거리이며, 이 통계는 한 정지 자세를 반복 관측한 결과다.
- RMF: 동일 footprint 및 padding으로 robot1–4의 경로·예약 구역을 생성했다. 세 구간 직선의 최소 중심 여유는 순서대로 0.95 m, 0.95 m, 1.50 m다. 실시간 이동 물체 회피의 합격 결과로 해석하지 않는다.
- 연속 주행 `capture.zDn5JE`. 첫 charge_A의 MoveTo가 Drive Gate의 `simulation clock unavailable or stalled` 판정으로 거절됐다. 주행 및 정차 기준 검증은 실패·미실행이다. 시험 하네스에 초기 안정화 대기를 추가했으며 재실행하지 않았다. Drive Gate나 Navigation 안전 설정으로 실패를 우회하지 않았다.
- 원본 로그와 bag은 이 호스트의 `/tmp/sensor-validation-review.P16CFA/` 아래 각 실행 ID 디렉터리에 있다. GT는 스캔 및 정차 평가에만 사용했다. 물리 로봇과 조작·협동 작업은 미검증이다.

```bash
# Jazzy와 최신 브랜치 설치 환경이 활성화되어 있어야 한다.
mkdir -p "$HOME/robot1-lidar-runs"
tools/experiment/sensor_round_trip/lidar_map_validation/capture.sh "$HOME/robot1-lidar-runs" unified
# Recorder 종료 확인 후
python3 tools/experiment/sensor_round_trip/lidar_map_validation/compare_scan.py /path/to/capture
```

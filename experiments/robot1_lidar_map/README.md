# 최신 main LiDAR 정합 시험

- 기준은 origin/main bf15de0670c7ffb86c7c1b901e54c6f467308f40, 기존 작업은 c01220f다. 별도 detached worktree에 이식했다. 원 작업과 실험 기록의 백업은 backup/에 있다.
- 지도 shop.pgm과 shop.yaml은 최초 de040b4와 두 기준에서 같은 blob이다. 840×520, 0.05 m 해상도, 원점 (-21,-13)이다. 기본 Nav2, AMCL, Drive Gate와 Collision Monitor 코드는 유지했다. ICP와 EKF는 opt-in이다.
- 최신 USD에서 외벽과 작업 설비가 이동했고, 위치 YAML에는 협동 집결 좌표 두 개가 추가됐다. 기존 목적지와 로봇1 AMCL 초기 좌표는 그대로다. Trial payload 위치 오류로 unified 시작이 실패했다. 최신 USD의 legacy 모드에서도 런타임 하드웨어와 공구 배치는 로드되며 선택형 시험 품목만 생략된다.
- capture.4lBuB7은 domain 138, LOCALHOST, Fast DDS, PhysX LiDAR 360 beams/scan, GT 평가는 시뮬레이션 시계, 차체 정지/무목표 조건이다. bag의 LaserScan 시각 TF로 AMCL 투영을 계산했고, 같은 시각으로 보간한 시뮬레이션 GT와 당시 base→laser TF로 평가용 투영을 계산했다. 312개 중 동일 기준의 292개 스캔, 투영별 88,184개 점을 비교했다. 점은 한 정지 자세의 반복 관측이다. GT 실제 위치 변화는 XY 각각 0.06 mm 미만이다.
- 점에서 가장 가까운 점유/자유 경계까지의 거리 중앙값은 AMCL 2.413 m, GT 3.000 m다. 8 cm 이내는 AMCL 0.00%, GT 0.99%다. 대응 범위와 구조물 후보 영역은 metrics.json에 있다. GT 공간 영역을 사용해 양쪽 모두 동일한 관측점을 분류했다. 근접 경계는 동일한 물리 구조물임을 보장하지 않는다.
- 같은 시각의 위치 중앙값은 GT (-8.500,-6.001), AMCL (-15.500,-7.700)이다. 차이는 약 7.20 m, 방향 차이는 약 0.025°다. 로봇1 단독에서 원본 USD pose 유지와 locations.yaml의 AMCL charge_A 사용이 이 차이를 설명한다.
- GT 기준 외벽, 기둥 주변, 공구 작업대, 창고 선반 영역의 불일치를 확인했다. 확보한 단일 시점에서 별도 부품 선반, 공구함 키 높이, 정비구역 트레이, 충전 구조물의 반사점을 확인하지 못했다.
- SQLite recorder는 종료 무렵 database is locked로 비정상 종료했다. 원본 DB integrity_check=ok, 모든 9개 토픽에 메시지가 존재한다. reindex로 metadata.yaml을 복구했다. 저장된 구간의 평가를 완료했으며 전체 녹화 종료는 성공으로 집계하지 않았다.
- 이전 charge_B 복구 PASS는 0.0645 m, 2.24°, 1.033 sim s였다. 이전 tool_rack 실패는 0.232 m, 2.04°였다. 최신 장면에서는 위치 불일치가 확인되어 목적지 이동·정차 재시험은 진행하지 않았다.
- 실물 LiDAR 시험은 미실행이다. 이번 스캔은 Isaac의 최신 PhysX 충돌 장면에서 생성된 ROS LaserScan이다.

## 재현과 증거

worktree/에서 bash ../capture.sh legacy로 수집하고 recorder 종료를 확인한다. 이후 Jazzy 환경에서 python3 ../compare_scan.py ../capture.4lBuB7을 실행한다. capture.4lBuB7의 bag/, lidar_map_overlay.png, metrics.json, points_*.csv, frame_and_map.txt, nav2.log 및 isaac-launch.log를 확인한다. scene_geometry.txt는 USD 원본의 정적 구조 비교 자료다. 최고 속도, 정지 거리, 전 경로 정합은 측정하지 않았다.

종료 시 Nav2 component container에서도 ImageMagick SIGSEGV가 기록됐다. 측정은 종료 신호 이전 저장분을 사용했다. 기록 중이던 SQLite를 읽는 분석 명령이 겹쳤으므로 다음 수집에서는 recorder 종료 후 파일을 연다. 실측 /robot1/map의 전체 셀은 저장 PGM/YAML로부터 복원한 점유 행렬과 일치했다. 실측 base_link→laser는 이동 (0.42, 0, 0.57) m, 회전 identity였다.

## 정식 파일 이식 후 재현

통합 후보 기준은 origin/main 75e7dc5다. bf15de0 이후 변경은 suction 하위 기능에 한정되고 지도, 장면, 런타임 센서 및 위치 설정은 동일하다. 그 기준에서 저장된 최신 장면 bag을 오프라인 재분석했다. 새로운 시뮬레이터 실행이나 실물 LiDAR 시험은 이 이식 단계에서 하지 않았다.

ROS Jazzy 및 이 checkout으로 빌드한 install을 활성화한 뒤 저장소에서 실행한다.

```bash
mkdir -p "$HOME/robot1-lidar-runs"
tools/experiment/sensor_round_trip/lidar_map_validation/capture.sh "$HOME/robot1-lidar-runs" legacy
# recorder 종료 이후, 실제 생성된 capture 디렉터리 지정
python3 tools/experiment/sensor_round_trip/lidar_map_validation/compare_scan.py /path/to/capture
```

이 디렉터리에는 정합 수치, 시각화, 토픽 메타데이터 및 TF·지도 비교를 보관했다. 원본 SQLite bag은 이전 run의 로컬 보관 자료다. 시험 도구는 원본 bag의 경로를 인자로 받는다.

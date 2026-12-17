# System V2 운영 계약 CPU 검증

8dc5a9e 기준으로 시연 운영 경로의 설정과 범퍼 예약 실패 처리를 확인했다. ROS Jazzy, Python 3.12.3, Node 24.13.0에서 구문 검사와 단위 테스트를 수행했다. Isaac, GPU, USD 물리, DDS E2E, 전체 빌드는 NOT TESTED다. 주행 시간, 충돌 여유, 센서 속도는 측정하지 않았다.

- lift_1의 기존 예약을 유지했다. lift_2 운반 중심은 x=15.30 m까지 가고 기존 예약 구역은 x=6.3 m에서 끝난다. 실제 대형 폭과 회전 여유를 확인할 수 없어 lift_2 출발을 차단했다. 관제·ROS 브리지·Isaac의 미등록 ID 거절로 lift_1 fallback을 제거했다.
- Nav2 사용자 YAML에도 공통 Pocket footprint를 적용한다. 기존 주행 튜닝과 Stop 검증을 유지했다.
- 차량 동작 한도 180초를 공통 설정에 두고 브리지는 결과 전달 여유 5초를 더해 최소 185초를 기다린다. 리프트 기본 120초를 유지했다.
- run.sh는 공통 설정 절대 경로를 내보낸다. ROS, Isaac 공통 로더, 사전 검사가 이를 사용한다. 보호된 래퍼의 로봇 목록과 CCTV 직접 읽기는 후속 변경이 필요하다.

## GPU PR #124 이후 후속 패치 목록

1. tools/system_v2/run.py의 robot_list()와 skill 로봇 검증에서 robots.yaml 직접 읽기를 ConfigLoader().load('robots.yaml')로 바꾼다. ROS 없는 sim 모드에서도 preflight.py처럼 소스 공통 모듈을 찾게 하고, 직접 실행 시 선택 경로를 출력한다. tools/system_v2/live_detection.py의 models.yaml도 공통 로더에서 읽는다.
2. isaacpjt/repair_shop/run_sim.py의 CCTV 직접 열기를 load_common('cctv.yaml')로 바꾼다. CCTV 토픽 원본은 cctv.yaml이다. sim_config.yaml의 미사용 vehicle_defaults.timeout_s를 제거한다.
3. nav_camera.py에서 shop_config.names의 NAV_CAM_RGB, NAV_CAM_DEPTH, NAV_CAM_INFO를 발행에 사용한다. 전환 후 shop_config.load_common()의 image_suffix 호환 주입과 해당 테스트를 제거한다. 기존 optical frame과 TF 계약을 유지한다.
4. wrist_cam_bridge.py에서 names.ns(self.ns, suffix)와 ISAAC_WRIST_RGB/DEPTH/INFO/OBSERVE, TOOLBOX_RGB/DEPTH/INFO/OBSERVE/STATUS를 사용한다. detect_server.py의 toolbox 스트림과 관측·상태 리터럴도 해당 상수로 바꾼다. QoS와 frame ID는 유지한다.
5. repair_bringup/launch/up.launch.py의 직접 기동에서 Isaac 스크립트 위치는 REPAIR_REPO 또는 패키지 share의 실제 소스 위치에서 찾는다. 외부 설정 경로는 로깅한 뒤 하위 프로세스에 전달한다.

## 재현 및 증거

저장소 루트에서 bash experiments/v2_operating_contracts/check.sh를 실행한다. 개별 메타데이터는 이 디렉터리의 run_*/metadata.json에 있다. 원본 로그와 dirty diff·설정 변경 스냅샷 및 자원 CSV는 실행 호스트 jeong-xps의 /tmp/repair-v2-runs/v2_operating_contracts/<run_id>/에 남아 있다. 이 임시 경로는 공유 저장소가 아니다.

| 실행 | 결과 |
| --- | --- |
| 9082a5b6 | Python·YAML·XML 구문 통과. PATH에 Node가 없어서 후속 실행 종료 127 |
| 15c11ce7 | 101 통과, 4 실패. 세 기존 기대값 실패와 검사 환경의 repair_navigation import 누락 |
| 885d5915 | 102 통과, 3 실패. 기준선과 동일 |
| 60be8dda | 원격 8dc5a9e에서 기존 실패 3건 재현. Pocket pedestal과 은퇴 driver 항목의 예전 기대값 |
| 6743c560 | 102 통과, 4 실패. 새 거절 테스트가 미빌드 ROS 액션을 먼저 import해 실패 |
| 5da38200 | import 순서 수정 후 103 통과, 기준선과 동일한 3 실패 |
| a8b95057 | 기준선 실패 3건을 deselect한 결과 103 통과, 종료 0 |

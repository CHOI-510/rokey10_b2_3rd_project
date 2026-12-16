# 교육장 시연 기능 추적

Draft #112 `a4ac9fe` 및 별도 운영 후보과 #111–#120의 이전 대조 이후, 운영 진입점 및 시연에 영향을 주는 미반영 항목을 중심으로 정리했다.

| PR / 원본 기능 | 최신 V2 경로와 운영 활성화 | 필요 조건과 시연 한계 |
| --- | --- | --- |
| #111 / 작업대 사선 관측, 다중 회수와 정리대 반환 | `repair_vision/manipulation/detect_server.py`의 작업대 관측 → `operations/repair_control/.../ops.py`의 Pocket CLEANUP → TaskManager 단품 반환 계획 → 공통 PickPlace. 기본은 단품 반환, `--toolbox-batch-cleanup`은 A/B를 각 슬롯에 적재해 한 번에 이동한다. GUI/Web은 같은 CLEANUP 요청을 보낸다. | A/B 모델, Pocket, 작업대·정리대 위치. 한 번의 운송에 여러 상자 적재와 홈 걸림 복구는 원본 독립 시험 경로다. 묶음 운송은 Fake에서 통과했고 실제 양쪽 슬롯·홈 걸림 복구는 물리 확인이 필요하다. |
| #112 / System V2 | `run.sh system` → `up.launch.py`; Pocket, 예약, 직접 접근 제어권, CCTV·GUI·Web·DB 경로 유지. `313a71d` 선택 인자와 `f5a4266` 사용자 Nav2 정지 가드 포함. | 같은 overlay·DDS·공통 에셋. 후보의 흡착 PickPlace는 실측 프로파일과 승인 모델을 요구한다. 기본은 미설정 상태로 차단된다. |
| #113 / 센서 융합, 정차 복구, 돌발 회피 | `robot.launch.py`의 센서 소스와 전용 monitor → MoveTo/Drive Gate. wrapper에서 `--scan-refine`, `--terminal-recovery`, Nav2·MoveTo 파일을 선택한다. | 검증된 센서·휠 YAML, 별도 정차/회피 검증. 격리 회피는 robot1 및 수납 외곽 실측이 필요하다. |
| #114 / 빈자리 인식과 먼자리 배치 | `arm_skills/worker_tray.py`의 정차 위치 탐색 → 상승·해제 pose IK → 배치. | 작업대 RGB-D, 실제 도달성. 후보는 단일 로봇 reservations와 검증된 접근 프로파일에서만 적재 자세·구역·LiDAR·Drive Gate를 확인하고 전진·복귀한다. 기본은 정차 배치다. |
| #115·#116 / 28개 정차 좌표 | #115 닫힘. #116은 `repair_common/config/candidates/parking_pr116.yaml`의 후보. | 운영 좌표는 기존값 사용. 특히 범퍼 리더 간섭. [좌표 비교](PR116_PARKING.md) |
| #117 / 사람·자동차 D455 검출 | `--forward-vision` → robot 네임스페이스의 `repair_navigation_vision/nav_camera_detector`; `nav_cam/detections`, `nav_cam/annotated`. | Isaac 렌더, 전방 D455 및 주행 Python, 승인 YOLO11n 체크포인트. 진단 전용 `run.sh vision`과 구별한다. |
| #118 / seg13 학습 기록·오프라인 손목 평가 | 운영 생성물과 분리된 평가 자료. 조작 Detect 및 범퍼에서 이미 서로 다른 모델 환경을 사용한다. | 팀 승인 seg13 파일·클래스, 협동용 별도 환경. 오프라인 결과로 실제 파지 합격을 대체하지 않는다. |
| #119·#120 / RGB-D 보조 감속 | 공통 구현 한 벌. `--vision-slowdown` → navigation vision 정책 → Drive Gate에서 허가된 속도에 한해서 감속. | `--forward-vision`, 정렬 depth·CameraInfo·optical TF. 카메라 유실 시 보조 감속 해제. 검출·감속 확인 전까지 감속 시연 합격으로 판정하지 않는다. |

후보는 `integration/v2-operations-a4ac9fe`에 있으며 Draft #112와 노트북 검증 브랜치는 그대로다.

## 원격 기준과 병합 판단

main `d8e6d561e1732dd81bb092795f41484d3201cc11`은 #112 `a4ac9fe682d95509de73efa12af96c95ce40d5c9`의 조상이다. `b2d5404→a4ac9fe`는 CHECKPOINT 변경 한 건이므로 아래 소스 충돌 결과는 동일하다. [PR별 전체 파일과 merge-tree 출력](evidence/pr_merge_tree.txt)

| PR | Base → Head | main / #112 충돌 | 판단 |
| --- | --- | --- | --- |
| #111 | `a575b28` → `97f50e5` (fork `48dbdea`) | 양쪽 충돌. USD, arm_link, 스캔·Detect 경로 겹침 | PORT. 순차 관측과 A/B 묶음 경로 유지. 독립 순간이동·홈 걸림 자동 재삽입은 HOLD. |
| #112 | `d8e6d56` → `a4ac9fe` | main fast-forward 가능 | MERGE 기준. 여기서는 별도 운영 후보의 부모로 사용했다. |
| #113 | `d8e6d56` → `b231132` (fork `9711f7c`) | main 자동 / #112 Drive Gate·MoveTo·회피 충돌 | PORT 완료. 현재 launch 선택 옵션을 사용한다. |
| #114 | `d8e6d56` → `c36e2c0` | main 자동 / #112 arm_link·run_sim·layout 충돌 | PORT. 정차 배치 및 보정 기반 원거리 후보. 원본 직접 wheel 실험은 합치지 않는다. |
| #115 | `d8e6d56` → `662592e` | 닫힌 제안, 제외 | SUPERSEDED. |
| #116 | `d8e6d56` → `2ad986f` | Git 양쪽 자동, 의미상 운영 좌표 충돌 | HOLD. 후보 YAML 유지. |
| #117 | `d8e6d56` → `4123436` | main 자동 / 보고서 충돌 | PORT 완료. V2 네임스페이스 및 Common RGB 계약 사용. |
| #118 | `d8e6d56` → `8dbd672` | main 자동 / 이름 변경된 오프라인 스크립트 충돌 | PORT 완료. `b2d5404`가 보존했다. |
| #119 | `b231132` → `9b1a72a` | main 자동 / V2 카메라·Drive Gate·회피 함수 충돌 | PORT 완료. 공통 한 벌을 사용한다. |
| #120 | `b231132` → `5bd8aa7` | #119와 동일한 충돌 | SUPERSEDED. #119와 비교하면 실험 문서 두 파일만 다르다. |

권장 순서는 #112 기반을 고정한 뒤 #111·#114 운영 포트, #113의 단일 회피 경로, #117 검출기, #119/#120 공통 감속 순이다. #118 기록만 이관하고 #116은 장면 재보정 전 보류한다. #119와 #120은 감속 함수, Drive Gate 연결, RGB-D/CameraInfo, TF, stale 처리 및 테스트까지 소스가 동일하다. V2 후보는 최종 Gate에서 허가된 명령을 한 번 스케일한다. 영점은 그대로 전달되고 검출 만료 시 완만하게 복귀한다.

## 운영 리소스 감사

| 리소스 | 기준과 운영 소비자 | 판정 |
| --- | --- | --- |
| USD·Mesh | `repair_common/config/assets.yaml` → AssetRegistry, `shop_config.py`, `spawn.py`, `unified_env.py`, 설비·lift, Coop, layout 검사 | 운영 환경은 nav_05, 물품 참조는 동일 카탈로그. OpenUSD에서 외부 MDL 5종은 미확인. #111의 옛 위치 USD를 통째로 적용하지 않는다. |
| 로봇, URDF·SRDF | `robots.yaml`, `robots/{robot_instances,robot_models,trays}.yaml` → 복제 Prim·ROS ID·TCP·홈, arm_motion, Isaac Lula/RMPflow | robot1·2 투핑거, 3·4 흡착 모델 사용. 별도 MoveIt URDF/SRDF와 USD 조인트·충돌 대응은 BLOCKED다. |
| 공구·판매 물품·트레이·선반 | Common `assets`, `locations`, `inventory`, `manipulation/skills` → 관제 계획·재고, Isaac PickPlace·Pocket·작업대, Detect 모델 라우팅 | 기존 공구·retail 경로 유지. legacy `waste`의 시험용 teleport 및 attach pick은 실제 arm_cmd에서 거부한다. 실제 폐기 파지가 필요한 작업은 HOLD다. |
| 레이저·안전 지도 | `robotics/repair_navigation/maps/{shop,shop_collision}.{yaml,pgm}` → AMCL/Nav2 map/안전 비용 지도, `locations.yaml` → spawn/AMCL home·관제 예약 | #112 정리대 레이저 지도 반영 유지. #116 지도·장면 동등성 미확인, 후보를 운영에 적용하지 않는다. |
| Nav2·EKF·센서 | `robot.launch.py`와 `repair_navigation/params` → wheel odom, 선택 ICP, EKF, AMCL, 정상+선택 회피 monitor | `map→odom→base_link`, 네임스페이스 TF. 실 sensor freshness/ICP는 현장 대상이며 CPU 호스트에는 rtabmap-odom 미설치. |
| 카메라·모델·names | `vision/{streams,models}.yaml`, 관측 프로파일 및 모델 환경 변수 → Isaac D455·Detect·주행 검출기·UI/CCTV | Isaac RGB와 검출기의 이중 suffix를 공통 설정으로 연결. 전방 출력·TF·단일 감속 계약 유지. CCTV AI는 진단 경로다. |

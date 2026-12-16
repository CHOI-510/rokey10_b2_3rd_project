# System V2 실행 구조

`repair_bringup`이 프로세스와 호스트 역할을 선택한다. 도메인별 소스 디렉터리는 MIGRATION_MAP을 따르며, ROS 이름과 인터페이스 정의는 기존 계약을 사용한다. 기본 이동 백엔드는 reservations + Nav2다. Open-RMF는 선택 패키지다. Voice와 MoveIt은 확장 지점이며 구현 상태는 NOT IMPLEMENTED다. 별도 URDF 원본 패키지는 미확보다.

| 경계 | 운영 계약 |
|---|---|
| GUI·Web → 관제 | 기존 WorkRequest, TaskCancel, WorkDone 서비스와 상태 구독 |
| 관제 → 주행 | 로봇별 MoveTo 액션과 예약. 정차 상태를 확인한 뒤 조작 요청 |
| 관제 → 팔 | PickPlace, 설정에 따라 ManipTask 액션. Isaac 경계는 기존 arm_cmd/reply 프로토콜 |
| 관제 → 조작 비전 | 기존 Detect 서비스. 로봇별 손목 RGB-D 묶음과 촬영 시점 TF를 사용해 해당 base_link의 PoseStamped 반환 |
| 관제 → 설비·DB | 기존 EquipmentCommand, 장비 브리지 및 SQLite 기록 |
| Isaac 앱 | 앱 하나, World 하나. 로봇 컨텍스트별 실행기와 통합 스텝 루프 |
| Standalone | ROS 테스트 클라이언트가 운영 Detect/PickPlace에 요청. 실행 중인 Isaac 및 해당 서버를 사용 |

`repair_common/config/assets.yaml`은 에셋 경로와 크기, 원본 커밋, 해시를 보관한다. Isaac 인스턴스 YAML은 Prim 바인딩을 보관한다. 스폰 위치와 하드웨어는 Common 로봇의 홈과 장소 설정에서 계산한다. 스폰 yaw는 장소 YAML에 기록된 1.571 rad를 사용하며 기존 Isaac의 1.570796 rad와의 차이는 0.000204 rad다.

공구상자 공급의 정면 스캔과 예약된 접근 위치 사이에서는 #110의 최신 TF 변환을 사용한다. 관측·파지는 통합 앱의 기존 실행 단계다. 손목 브리지의 관측 관절 분기와 선반·트레이·작업대별 전체 프로파일은 후속 범위다. 현재 스킬 실행기는 기존 작업 수명주기를 보존하며, 공통 start/step/cancel/result 계약의 전체 전환은 미완료다.

LiDAR, MPPI, 로컬·글로벌 코스트맵의 기존 주행 설정을 유지했다. 구성상 LiDAR 장애물 마킹 범위는 8 m, 레이 트레이스는 10 m다. 물리 장애물 선제 회피와 궤적 자연스러움은 이 숫자로 판정할 수 없어서 미검증이다. 전방 및 CCTV 카메라의 추론 모델은 MODEL MISSING이다. 기존 카메라 발행 경로는 유지한다.

## PR #112 후속 완료표

아래 상태는 현재 구현과 CPU 근거를 뜻한다. 물리 검증 결과는 VALIDATION에 구분한다.

| 항목 | 구현 상태 | 정의 → 실제 소비 / 공통값 여부 | 실행·검증 및 잔여 조건 |
|---|---|---|---|
| 로봇 모델·Prim·관절·장착 | PARTIAL | `repair_common/config/robots/{robot_models,robot_instances}.yaml` → `spawn.py`, `arm_motion.py`, `arm_link.py`. 홈과 경유점·Lula 모델·장착은 공통 정의. 관절 한계는 런타임 articulation에서 읽음 | `./run.sh check --usd`. USD–URDF 물리 대응 NOT TESTED |
| 홈 트레이·형상·좌표 | IMPLEMENTED | `robots/trays.yaml`, 카탈로그의 #52 USD → `robot_hardware.py`, `unified_env.py`, `toolbox_grasp/tray_insert.py`. 슬롯 배치/깊이와 USD 치수 대조. 위치는 합성 USD의 슬롯 Prim에서 계산 | `./run.sh sim --robots 1 --tray-profile pocket`. 충돌 형상 CPU PASS. 기존 `stable` 유지. 적재·재파지 물리 NOT TESTED |
| 카메라·TF | PARTIAL | `manipulation/observation_profiles.yaml`의 손목 Prim·프레임 → `wrist_cam_bridge.py`, `coop_task_runner.py`. 고정 CCTV 위치는 `cctv.yaml`, 전방 RGB 입력은 `vision/streams.yaml`. 축 변환과 USD 장착은 물리 검증 필요 | Detect 프레임·TF 계약 시험. 실측 장착·동적 TF NOT TESTED |
| 창고·정리대·작업대·충전소 | PARTIAL | `locations.yaml` → 관제 예약, Nav2 초기 위치, Isaac 스폰. 작업대 오프셋·품목 바인딩은 `manipulation/skills.yaml` → `ArmTask`. Prim 실측과 일부 USD 배치가 남음 | Fake 공급·회수, CPU 배치. 실제 정차 오차 NOT TESTED |
| 품목 규격·파지 방향 | PARTIAL | `assets.yaml`, `inventory.yaml`, `manipulation/skills.yaml` → 에셋 Registry 및 ArmTask. 엔진오일·워셔액은 기존 상부 파지 경로. 전구 상자는 기존 `missing_item_usd` 차단 유지 | `./run.sh standalone --plan FILE --domain 211`. 품목별 실파지 NOT TESTED |
| 정면·상부 관측과 소유권 | IMPLEMENTED | `observation_profiles.yaml` → `bridges/observation.py`, `toolbox_grasp/runtime.py`, 관제 `toolbox_supply.py`. 관측 상태가 팔 실행기를 점유. 카메라 브리지는 촬영·TF 발행. 정면/상부 요청에 토큰과 접기 ACK 적용 | Fake 관측 계약 PASS. 기구학·실촬영 및 접근 물리 NOT TESTED |
| 트레이·작업대·범퍼 관측 | PARTIAL | 트레이는 안착 자세·실시간 geometry로 재파지. 작업대 상부 프로파일은 기존 관측 자세. 범퍼는 `coop_task_runner.py`의 별도 survey·observe 단계 | 트레이/범퍼 독립 조작 비전 모델과 작업대 위치별 회수 인식 미완성 |
| 파지·적재·재파지·작업대 배치 | IMPLEMENTED | `arm_skills/{grasp,tray,workbench}.py` → `ArmTask`. Toolbox 몸통 파지와 홈 삽입은 `toolbox_grasp/{runtime,tray_insert}.py`로 분리. 단독 단계와 기존 연속 PickPlace가 동일 동작을 사용 | CPU 단계·오류 계약. 정지 중 GPU 동작 NOT TESTED |
| 작업대 회수 및 2대 범퍼 운반 | PARTIAL | 기존 시나리오·PickPlace 회수와 `CoopTaskRunner`의 파지·운반·하역 경로 보존. 단일 로봇 단계 계약으로 협동 전환 미완료 | Fake 기존 회수 통과. 전용 작업대 회수와 2대 독립 GPU 실증 NOT TESTED |
| Home·Stow·Recovery | PARTIAL | 공통 Home 각도 → `arm_motion.py` → `SkillExecutor`의 물리·벽시계 제한과 ROS 결과. 현재 독립 Recovery는 공통 수납 경로 사용 | 실패·취소 단위 계약. 실패 유형별 복구·그리퍼 상태 실증 NOT TESTED |
| 독립 실행 | IMPLEMENTED | 단계 YAML → `standalone_plan.py` → 기존 `run_sim.py` World·로봇 컨텍스트·에셋·실행기. ROS 관제·Nav2·Detect 서버 없이 시작. 파지는 사용자가 기록한 base-frame pose 필요. 다음 단계는 실제 앞 단계가 만든 상태를 소비 | `./run.sh standalone --plan FILE --tray-profile pocket --domain 211 --headless`. 카메라 단독 결과는 RGB-D 획득이며 모델 인식과 별도. 전체 GPU NOT TESTED |
| 비전 역할·모델 경로 | PARTIAL | `vision/{streams,models}.yaml` → 조작 Detect, navigation/surveillance 역할별 ROS 노드. 두 역할은 카메라별 시간·프레임과 MODEL MISSING 진단을 발행. 거리·추적 결과는 모델/백엔드 미구현 | `./run.sh vision --role navigation\|surveillance`. 실제 위험·트랙 출력 NOT IMPLEMENTED |
| 풋프린트·선제 회피 | IMPLEMENTED | `safety/navigation.yaml` → `nav_profile.py` → 로봇 launch. 10 m 로컬 창, MPPI 3.2 s, 8 m 마킹 및 10 m 레이트레이스, 0.85 m 인플레이션, 평활화 제한, 정지 폴리곤. 주기적 재계획에는 Jazzy 기본 트리를 사용 | `./run.sh navigation --robots 3 --nav-profile anticipatory`. 범위·정지 계약, 포켓 외곽 CPU PASS. 궤적과 정지거리 NOT TESTED |

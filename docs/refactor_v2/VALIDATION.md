# V2 검증 기록

목적은 패키지 이동, 공통 에셋과 로봇 인스턴스, 실행기 추출 이후의 회귀 확인이다. ROS Jazzy, Python 3.12, OpenUSD 26.11을 사용했다. Fake ROS와 정적 USD 검사에서 물리 움직임은 샘플링하지 않았다. 실제 궤적, 접촉력, 관절 토크, 성공률은 N/A다.

실험 메타데이터, 명령, 설정 스냅샷, 원본 stdout/stderr는 개발 PC의 `/tmp/repair-v2-runs/<experiment>/<run_id>/`에 보존했다. 디렉터리는 공유 저장소가 아니다. Fake 로그 사본은 해당 Run의 `logs/`에 있다.

| 실험 | 상태 | 결과 및 재현 | Run ID |
|---|---|---|---|
| phase1 | FAIL → 수정 | 이동 후 테스트 루트 오류 7건·초기화 오류 8건. Phase 2에서 실제 테스트 경로 교정 | `run_20261216T081745874993Z_jeong_phase1_a0a5abe9` |
| phase1-layout | FAIL → 환경 복구 | 시스템 Python에 pxr 미설치. OpenUSD 26.11 가상환경으로 재실행 | `run_20261216T081814937731Z_jeong_phase1-layout_0687f077` |
| phase2 | PASS | `./test.sh` 264건, `python3 tools/layout/check_shop.py` 통과 | `run_20261216T081942872307Z_jeong_phase2_e738499e` |
| phase8-build-final | PASS | `./run.sh build --executor sequential` ROS 11개, 24.7 s wall, 종료 0. 기존 pytest-repeat setuptools 경고 | `run_20261216T082906999735Z_jeong_phase8-build-final_08e08829` |
| phase8-smoke | PASS | 도메인 204·localhost에서 `REPAIR_SMOKE_DIR=/tmp/repair-v2-smoke ./test.sh --smoke`. Fake 관제 공급·회수·복귀 완료, 종료 0. 공유 메모리 포트 경고는 있었으나 작업과 통신은 완료 | `run_20261216T082505801739Z_jeong_phase8-smoke_a78acd7d` |
| phase8-smoke-final | PASS | 도메인 208·localhost. 264건 및 Fake 공급·회수·복귀 재실행, 135.743 s wall, 종료 0 | `run_20261216T083032550311Z_jeong_phase8-smoke-final_2c18ae7d` |
| phase8-final-contract | FAIL | 234건 통과, RMF 후보 그래프 5건 실패. 동일 실행의 `./run.sh check --usd` 및 `python3 tools/layout/check_shop.py` 통과. 범퍼 거치대 최단 거리 0.34 m (2개 목적지, 정적 계산) | `run_20261216T082757086558Z_jeong_phase8-final-contract_77b92ddd` |
| phase8-baseline | FAIL | 기준 main에서도 동일 RMF 그래프 5건 실패. `toolbox_scan` 후보에 연결이 없다. 기준선 Detect fixture 실패 1건은 촬영 시점과 유효한 전방 TF를 넣어 수정했다 | `run_20261216T082648596552Z_jeong_phase8-baseline_3f93cab9` |
| phase8-spawn | 부분 PASS | 비 RMF 계약 121건 통과. 원본을 임시 경로에 복사한 검사에서 USD 의존성 경고, 이전 YAML을 직접 읽던 테스트 1건 실패. 두 경로를 교정했다 | `run_20261216T082857710581Z_jeong_phase8-spawn_ff07e76a` |
| phase8-final-cpu | PASS | `./test.sh` 264건, `./run.sh check --usd`와 `python3 tools/experiment/verify_cpu_logical.py` 통과. 임시 디렉터리에서도 로컬 reference를 재연결해 4대 구성, 범퍼 경로 정적 검사 | `run_20261216T082946361613Z_jeong_phase8-final-cpu_6e80b9f8` |
| phase8-vision-final | PASS | ROS 설치 환경에서 비전 단위 및 Detect 계약 8건. 촬영 시각, 광학 프레임 및 잘못된 프레임 거절 확인 | `run_20261216T083142916273Z_jeong_phase8-vision-final_1e53caad` |

계약 테스트 재현

```bash
source /opt/ros/jazzy/setup.bash
source .v2-build/install/local_setup.bash
python3 -m pytest -q repair_bringup/test robotics/repair_navigation/test \
  robotics/repair_vision/test extensions/repair_openrmf/test \
  isaacpjt/repair_shop/test isaacpjt/repair_shop/toolbox_grasp/test_scan_geometry.py
python3 tools/layout/check_shop.py
```

## 실제 실행과 남은 검증

```bash
./run.sh check
./run.sh build
ISAAC_DIR=/path/to/isaacsim ./run.sh sim --robots 1
./run.sh vision --role manipulation
./run.sh skill toolbox.front_scan --robot robot1
./run.sh system --robots 3 --domain 141 --toolbox-supply-only
./run.sh scenario toolbox_supply --item toolbox_A
```

- NOT TESTED — GPU에서 조작 이미지, 프레임 시차, D455 TF 및 팔 수납 ACK 확인. `REPAIR_TOOLBOX_WEIGHTS`와 `REPAIR_RETAIL_WEIGHTS`에 각 모델 경로를 지정한다.
- NOT TESTED — 1대 정차·정면 스캔·파지부터 시작해 홈 트레이 안착, 이후 주행·재파지·작업대·반환으로 확장한다. RGB-D 및 TF 시차(ms), 접촉 및 파지 결과, 시뮬레이션 시간(s), 벽시계 시간(s)을 각각 기록한다.
- NOT TESTED — 3대 Nav2 및 sensor odom 실증, 전방 장애물 감지·정지 거리(m), 측면 여유(m), 속도·가속도·저크. 실물·GPU에서 모드 일치와 충돌 모니터부터 확인한다. 두 로봇 협동은 한쪽 실패와 양측 정지까지 검증한다.
- NOT TESTED — 현장 설비, GUI·Web 실운영, 멀티 PC DDS. Open-RMF는 기준선부터 남은 그래프 문제가 해결된 뒤 실행한다.
- UNVERIFIED — 홈 트레이 통합 물리, 개별 로봇 USD/URDF 대응, Isaac MDL 해석, 장비 데모의 외부 텍스처, 범퍼 재질의 레이어 바깥 Prim 대상 경고. 사라진 외부 재질은 임의로 대체하지 않았다.
- NOT IMPLEMENTED — 전방·CCTV 추론, 공통 스킬 계약의 전면 전환, 전체 관측 프로파일, 독립 트레이 적재 CLI, Voice, MoveIt.

## PR #112 후속

단독 정면 관측 계획 예시. 등록된 위치를 사용하며 추가 ROS 응용 노드가 필요 없다.

```yaml
start_at: toolbox_scan
stages:
  - skill: front_scan
```

`grasp` 단계는 `item` 및 같은 정차 위치에서 획득한 `pose_base: [x, y, z, yaw]`(m, rad)를 요구한다. 같은 실행에 `tray_load`, `tray_retrieve`, `workbench_place`를 선택할 수 있다. 작업대 배치에는 등록된 `preset`이 필요하다. 파지·적재 이력 없이 후속 단계를 호출하면 실패한다. 이 실험은 주행 중 물품 상태나 위치 전환을 대체하지 않는다.

- PASS · OpenUSD 홈 트레이 `run_20261216T084415013829Z_jeong_pocket-cpu_4388c0cb`. 4대 생성, gripper 각 29개/suction 각 5개 충돌 Prim. 차체 좌표 최대 반폭 (0.46125, 0.39158) m, Nav2 한계 (0.52, 0.42) m. 인증 범위는 빈 트레이의 정적 형상이다.
- 진단 · 첫 홈 트레이 검사 `run_20261216T084324008009Z_jeong_pocket-cpu_cc1063c3`는 CPU 환경에서 Isaac stage getter를 호출해 실패했다. 동일 함수가 검사 대상 USD stage를 받도록 바꿔 통과했다.
- NOT TESTED · 선제 회피 프로파일의 검증은 동일 시드에서 baseline과 비교한다. 표본당 장애물 출현 이후 최초 감속/재계획까지 시간(s), 최소 여유 거리(m), 최고 저크(m/s³), 경로 길이(m), 정지 여부를 기록한다. 렌더와 PhysX 실행은 이번 작업에서 수행하지 않았다.
- PASS · ROS Jazzy 기본 패키지 11개. 신규 계층 공통 YAML 설치 확인. 후속 빌드 `run_20261216T084706147549Z_jeong_final_7fb6a6be`에서 빌드는 통과했고, 이어진 품목 계약의 이전 YAML 키 검사 1건을 운영 경로 검증으로 수정했다.
- PASS · 계약 119건, 홈 트레이 합성 및 사전 검사 `run_20261216T084828345903Z_jeong_verified_941ee854`. 테스트에는 기존 주행·비전·bringup 계약도 포함한다.
- PASS · 설치된 두 비전 역할 노드에서 `diagnostic_msgs/msg/DiagnosticArray`의 MODEL MISSING 수신. 영상 추론 결과는 미검증. `run_20261216T084905107106Z_jeong_roles_5ec7e220`. 최초 실행의 ROS CLI 타입 자동 탐색 실패는 명시 타입으로 재실행했다.
- PASS · 단위 267건 및 Fake 공급·회수·복귀. 격리 도메인 211, 133.811 s wall, 종료 0. `run_20261216T084834021580Z_jeong_smoke_d8be5cd0`. 원본 로그·설정은 개발 PC `/tmp/repair-v2-followup/`에 있다.

## 운영 안정화 후속

- Jazzy 빌드 11개 PASS · run_20261216T090142632704Z_jeong_build_e0882b00.
- 변경 대상 계약 48건, 소스 및 USD 검사 PASS · run_20261216T090544023251Z_jeong_focused_a6947813. 최초 집중 실행의 Isaac 스텁 캐시 간섭을 교정했다.
- 이전 중간 커밋에서 단위 269건, Fake 공급·회수·복귀 PASS · run_20261216T090240519199Z_jeong_smoke_be3370f7. 마지막 변경 후 중복 전수 검증은 수행하지 않았다.
- 로봇이 연결되지 않은 Runtime CLI는 UNKNOWN 및 종료 2를 반환했다. 실제 READY, Stow·Fixture 및 Live 카메라 물리는 미검증이다. 원본 실행 로그와 설정은 개발 PC /tmp/repair-v2-ops에 보존했다.

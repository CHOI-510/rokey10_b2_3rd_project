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

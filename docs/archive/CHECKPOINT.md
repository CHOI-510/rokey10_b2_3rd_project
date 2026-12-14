# PR #43 순차 통합

> 이 문서는 통합 이전의 진행·검증 기록이다. 현재 상태는 [PR #51 통합 상태](../PR51_BASELINE.md) · [실행 매뉴얼](../PR51_RUNBOOK.md)를 참고한다. · [2026-12-15 실측 결과](../../experiments/pr51_integration/run_20261215_teamlead_robot1/report.md). 통합 연결성은 확인했으며 최종 작업 상태는 `T001 FAILED`다.

- A WIP. 기준 origin/main `b2df5fbe2a16b09c064cbda2b2e7f84b70bed295`, 읽기 전용 #43 `4efe26ad84e1b498e2c009f598fec90aa0d95070`.
- 첫 변경은 `repair_common/config/{locations,inventory}.yaml` 및 `repair_common/repair_common/names.py`의 신규 품목 ID와 반납 계약이다. 시험 자산 검증 전 초기 재고는 0이다.
- GPU PENDING. 초기 점검에서 RTX 2060 12,288 MiB에 RMF 공동 시험 Isaac 5.1.0 프로세스가 실행 중이었다. 호스트 ROS Jazzy.
- 작업 위치 `/home/eunjeong/rmf_sprint_A/pr43-integration`. A Base는 main이며 C → B → D는 직전 단계 브랜치를 Base로 사용한다. PM 순차 병합 후 후속 Base 변경 및 diff 재검토가 필요하다.
- A PARTIAL. `run_sim.py --environment unified`로 시험 품목 5개와 공구세트·화물 구획 트레이를 세션 레이어에 추가한다. 기본 모드는 legacy다. `spawn.py`, `unified_env.py`, `sim_config.yaml` 변경. #41 도구 배치는 공통 경로에서 한 번 실행한다.
- CPU 관제·재고 회귀 107 PASS. 첫 실행은 전체 재고 기대값 4건 FAIL, 다음 실행에서 신규 품목 0개도 함께 확인했다. OpenUSD 1대 시험 PASS (강체 5, 트레이 충돌체 6, 배치 프레임 2, 물리 스텝 0).
- Run ID 및 로그 (이 호스트에서만 접근 가능, `/home/eunjeong/rmf_sprint_A/pr43-runs` 아래 실험명/Run ID/logs/stdout-stderr.log)
  - `run_20261214T122646309131Z_jeong_pr43_a_catalog_dc05f591` FAIL, 17.19 s wall
  - `run_20261214T122736519554Z_jeong_pr43_a_catalog_9dd015e1` PASS, 16.79 s wall
  - `run_20261214T122849770421Z_jeong_pr43_a_environment_1b14d8c5` PASS, `python experiments/pr43_a_environment/verify_stage.py` (usd-core, PyYAML, numpy)
- GPU 재현 (GPU가 비어 있고 격리 도메인 예약 후): `export ROS_HOME="$(mktemp -d)"`, `ISAAC_DIR="$HOME/isaacsim-5.1.0" ISAAC_LOG_PATH="$ROS_HOME/isaac.log" ROS_DOMAIN_ID="$PR43_TEST_DOMAIN" isaacpjt/repair_shop/run_isaac.sh --headless --robots robot1 --play-on-start --environment unified`.
- NOT TESTED. Isaac 물리 안정성, 다중 로봇, Fake ROS smoke, Nav2 맵 정합 및 선반 접근. 공용 라이저·패드는 기존 모듈을 유지하며 통합 런타임 연결은 남아 있다. 위치/재고 계약의 stock은 기존 정차점으로 시험 PartsRack과 별개다. 좌표와 접근성을 GPU에서 검증한 뒤 운영 재고를 활성화한다.
- 자산 교체 지점 `sim_config.yaml`의 `unified_env.trial_items/trial_tray` 및 `unified_env.py`의 시험 형상 생성. 실측 치수·질량·트레이 여유와 B의 파지/배치 자세를 확정하면 USD 지지·충돌 검사, 적재/재파지, 주행 검증을 반복한다.

## C — 비전
- A Draft [#45](https://github.com/CHOI-510/rokey10_b2_3rd_project/pull/45), HEAD `5b70e2a8d7a5d540305ce3e57d569babd8b17716`.
- C PARTIAL. `detect_server.py`, `segmentation.py`, `wrist_cam_bridge.py`, `run_sim.py`, `pc_c.launch.py`, 공통 토픽·패키지 의존성 변경. 동일 로봇/시각의 RGB-D/CameraInfo/TF 및 요청 품목 인스턴스로만 Detect 성공을 반환한다. 관측 Quaternion은 가시 점군 긴 축이며 180° 방향 대칭이 남는다. 센서 시계는 ROS wall clock이므로 PC A/C 시간 동기화가 필요하다. 카메라 요청에 따른 팔 자세 변경은 수행하지 않는다.
- Fake DDS PASS `run_20261214T123134528058Z_jeong_pr43_c_detect_4ff65c7c`, 1.615 s wall. 두 namespace, 1.0 m 합성 depth, 0.25 m 합성 X 이동, 단위 Quaternion 및 미식별/프레임/누락 거부. `python3 experiments/pr43_c_vision/verify_detect.py` (Jazzy와 repair_interfaces 설치, 저장소 repair_vision/repair_common을 PYTHONPATH에 추가, localhost 격리).
- OpenUSD PASS `run_20261214T123154494518Z_jeong_pr43_c_wrist_layout_d775751a`. 원본 해시 일치, 광학 정합 오차 0.00 mm/0.00° (출력 자릿수 기준). Raw 로그는 위 공통 로컬 경로의 `pr43_c_detect`, `pr43_c_wrist_layout` 아래 보관했다.
- GPU 재현 전 `python3 isaacpjt/repair_shop/tools/make_robot_layout_usd.py --src isaacpjt/repair_shop/assets/environment_setting_robot1_nav_05.usd --dst isaacpjt/repair_shop/assets/pr43_trial_wrist.usd --arm-forward 0.0`. 위 A launch 명령에 `--scene-usd isaacpjt/repair_shop/assets/pr43_trial_wrist.usd --wrist-camera` 추가. PC C `ros2 launch repair_bringup pc_c.launch.py weights:=/path/to/model.pt device:=cpu`. 클래스 매핑은 detect_server의 `item_classes` 파라미터. 모델 없는 상태에서 서비스는 실패를 반환한다.
- 실제 CV NOT TESTED. Isaac RGB-D 전송은 F의 두 로봇 Headless 시험에서 PASS. Depth-only 및 GT는 이 서버의 성공 경로에 연결하지 않았으며 별도 평가도 NOT TESTED. 최종 모델·자세·렌더 시점 동기화 검증이 병합 조건이다.

## B — 관측 기반 파지 입력
- C Draft [#46](https://github.com/CHOI-510/rokey10_b2_3rd_project/pull/46), HEAD `183587460ee606d6c8168b956fb6887b8625c278`.
- B PARTIAL. `observed_pick.py`, `pick_place_server.py`, `arm_link.py`, `sim_config.yaml`. PickPlace.action 유지. 명시적 `observed_pick:=true`에서 로봇 프레임·관측 시각·수치·Quaternion을 검증하고 별도 Isaac 명령으로 전달한다. Isaac은 미완성 이송을 `observed_transfer_unavailable`로 거부한다. 기존 서비스 기본 경로는 그대로 둔다.
- CPU mock PASS `run_20261214T123328756731Z_jeong_pr43_b_observed_pick_2c4c5ee6` (0.138 s wall). `PYTHONPATH="$PWD/repair_manipulator:$PWD/repair_common" python3 experiments/pr43_b_manipulation/verify_observed_pick.py`. 로컬 raw 로그는 공통 위치의 `pr43_b_observed_pick` 아래에 있다.
- BLOCKED. 다섯 품목의 실측 grasp offset 및 placement yaw는 null. #35/#40 물리 파지의 공용 World 제어, 트레이 안착·주행 자세 확인, 재파지·배치, 공구 반납과 관제 알림/DriveGate 안전 정지 연동이 남아 있다. B 물리 및 GT 진단은 NOT TESTED. C GPU 재현에 실제 모델 및 품목별 프로필을 공급한 뒤 이송을 단계별로 검증한다.

## D — 협동 운반
- B Draft [#47](https://github.com/CHOI-510/rokey10_b2_3rd_project/pull/47), HEAD `ef97f8a96caa8fb3c682f1a267de34dff0bbf7ff`.
- D PARTIAL. `coop/leader_follower_ctrl.py`의 기존 이탈·선회·도킹에 선택 경유점 추가. `coop/coop_bumper_demo.py --corridor-waypoint X_M Y_M YAW_DEG`는 격리 데모에서 검증한 좌표만 반복 입력한다. 기본 3구간 유지.
- CPU PASS `run_20261214T123456877854Z_jeong_pr43_d_corridor_9d53c7ee` (0.185 s wall), `python3 experiments/pr43_d_cooperative/verify_corridor.py`. 기존 3구간, 경유점 추가 5구간, 연속 위치·방위각, 동일 도킹, 비유한 입력 거부.
- CPU Mock PASS `run_20261214T123533901501Z_jeong_pr43_d_regression_24590470` (1.207 s wall), `python3 -m pytest -q isaacpjt/repair_shop/coop/test_execution.py` (15 passed). 로컬 로그는 공통 경로의 `pr43_d_corridor`, `pr43_d_regression` 아래.
- D 운영 연동 BLOCKED. #43 브리지는 직접 MoveTo·장애 시 폴백 및 정지 확인 단축을 포함해 현재 RMF 제어권 계약에 그대로 연결할 수 없다. 다음 단계는 승인 경로에서 쌍 제어권을 원자적으로 인수하고 공용 World에서 각 베이스·팔 물리 정지, 적재물 안정 및 제어권 반환을 확인한 뒤 기존 CooperativeTransport 결과를 채우는 것이다. 기존 관제의 정지 미확인 시 예약 유지 경로를 재사용한다. GPU 협동 운반·취소 NOT TESTED.
- E 독립 변경 보류. 현재 라이다 해상도는 고정 360빔이며 #43 각도식은 이 조건에서 동일하다. Nav2 주행·안전 설정과 정차 좌표 개정은 맵 대조 결과가 필요하다. 기존 DriveGate·라이다 CPU mock 34 PASS. 첫 실행 `run_20261214T123838397201Z_jeong_pr43_f_drivegate_50d49ab6`은 Isaac 모듈 경로 누락으로 수집 FAIL. `PYTHONPATH="$PWD/isaacpjt/repair_shop:${PYTHONPATH:-}" python3 -m pytest -q repair_navigation/test/test_drive_gate.py isaacpjt/repair_shop/test/test_physics_lidar_noise.py` 재실행 `run_20261214T123852481822Z_jeong_pr43_f_drivegate_8e0bce93` PASS, 0.939 s wall (격리 Jazzy).

## F — Headless 및 통합 검증
- F Draft [#49](https://github.com/CHOI-510/rokey10_b2_3rd_project/pull/49). D Draft [#48](https://github.com/CHOI-510/rokey10_b2_3rd_project/pull/48), HEAD `ca4d6ee9377dcbb161ee0aa71218fe01f8bc84d7`.
- F PASS (아래 범위). `experiments/pr43_f_validation/{run_headless,probe_wrist,compare_map}.py`. 기존 Isaac 런처, GPU 잠금 및 ROS Jazzy 환경을 사용한다. 도메인은 실행자가 지정하고 ROS_HOME·로그를 격리한다. DB 사용과 로봇 이동 명령 없이 소유한 Isaac 세션만 정리한다.
- GPU 첫 기동 `run_20261214T123424632847Z_jeong_pr43_f_gpu_smoke_15bc79ed` 프로세스 종료 코드 124 (95 s 시간 제한), 별도 수신 `run_20261214T123520155009Z_jeong_pr43_f_wrist_probe_3f03057b` PASS (robot1 640×403, 유효 깊이 257,920 픽셀, 중앙값 0.300 m, 1세트). 이후 종료를 포함한 통합 스모크 `run_20261214T123646873502Z_jeong_pr43_f_two_robot_e2778996` PASS, 21.337 s wall. 640×403 및 동일 stamp RGB/Depth/CameraInfo/TF 각 1세트. robot1 유효 깊이 241,065 픽셀, 중앙값 3.721 m. robot2 유효 깊이 204,305 픽셀, 중앙값 5.630 m. 배경 포함 전체 영상의 유한 양수 픽셀 통계다. 관측 정확도와 물리 파지 측정은 N/A.
- GPU 재현. C의 손목 USD 생성 뒤 Jazzy와 빌드한 repair_interfaces를 source한다. `PYTHONPATH="$PWD/repair_vision:$PWD/repair_common:${PYTHONPATH:-}" python3 experiments/pr43_f_validation/run_headless.py --isaac-dir "$HOME/isaacsim-5.1.0" --scene isaacpjt/repair_shop/assets/pr43_trial_wrist.usd --robots robot1,robot2 --domain "$PR43_TEST_DOMAIN"`.
- 맵 정합 PARTIAL `run_20261214T123719087283Z_jeong_pr43_f_map_comparison_2ff76bc0`, `python3 experiments/pr43_f_validation/compare_map.py`. 0.05 m 맵 정차 셀 5/5 free, 가구 지지면 셀 5/5 occupied, 공구세트 수평 이격 0.824–0.829 m, PartsRack 시험 화물은 기존 stock에서 9.252–10.107 m. 선반 정차·도달 불일치로 A 승인 차단. 통과 궤적, footprint, 물리 안정성은 미측정이다.
- 스택 CPU 회귀 107 PASS `run_20261214T123700968876Z_jeong_pr43_f_stack_regression_f2a71adc` 17.150 s wall, `./test.sh`. 격리 Fake ROS smoke 재실행 PASS `run_20261214T124013598943Z_jeong_pr43_f_fake_smoke_f8063816`, 149.456 s wall, exit 0. Fake 운반 → 정비 완료 → 폐부품 배출 → 공구 회수 및 반납 → 두 로봇 복귀 → 관제 SUCCESS. 첫 실행 `run_20261214T123734131064Z_jeong_pr43_f_fake_smoke_01db077d`은 11개 패키지 빌드와 CPU 회귀 통과 후, 회수 중 150 s 제한으로 exit 124. 두 Run의 로컬 크기는 각각 700 KiB·59 MiB이며 `fake/repair_smoke_launch.log`에 ROS 로그가 있다.
- 로그와 생성 USD는 호스트 로컬이다. 원본 Run 위치 `/home/eunjeong/rmf_sprint_A/pr43-runs/<실험명>/<Run ID>`, `logs/stdout-stderr.log` 및 Headless `isaac*.log` 열람. 공유 경량 메타데이터는 `experiments/pr43_f_validation/evidence`에 있다.
- 재개 `cd /home/eunjeong/rmf_sprint_A/pr43-integration && git fetch origin && git switch integration/43-f-validation`. 단계별 수정은 담당 브랜치에서 진행한다. 필요시 F는 재검토 후 Base 변경.

### Fake 스모크 재현

Jazzy를 source하고 별도 실행 디렉터리에 빌드한다. 테스트에만 사용할 DDS 도메인을 `PR43_TEST_DOMAIN`에 지정한다.

```bash
trial_dir="$(mktemp -d)"
export ROS_HOME="$trial_dir/ros" REPAIR_SMOKE_DIR="$trial_dir/fake"
export ROS_DOMAIN_ID="$PR43_TEST_DOMAIN" ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
colcon --log-base "$trial_dir/colcon-log" build --base-paths "$PWD" \
  --build-base "$trial_dir/build" --install-base "$trial_dir/install" \
  --executor sequential --packages-up-to repair_bringup
source "$trial_dir/install/setup.bash"
./test.sh --smoke
```

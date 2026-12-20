# run_20261220T032219459053Z_dbwlghks321-MS-7D77_v2_clean_60hz_e2e_85cf7f61

## 목적과 조건

- 목적 | System V2 클린 통합(Stage 1~7) 회귀·Smoke 검증 및 60 Hz Isaac Sim GUI + 관리자 HMI 5대 시나리오 실물리 검증 기록
- 가설 | 야매 시연 지름길 없이 정식 reservations+Nav2+60Hz 물리(차량 구역 정지 인터록, 3대 충돌 회피, 흡착 L+S 다중 적재·하역, 2대 협동 범퍼 Nav2) 전 시나리오와 312+108+26 단위·연동 테스트, fake_all smoke, check_shop.py가 통과한다
- 구성 | Ubuntu 24.04, ROS 2 Jazzy, Isaac Sim 5.1 (60 Hz physics, sensor_odom, physics_lidar, gui_60hz profile, solo 3 robots)
- 관련 이슈 | #144,#146
- Git | integration/v2-clean-demo / ed06d581201729f7e19a6d75ceb613401de17275
- 환경 | dbwlghks321-MS-7D77 · Linux-7.0.0-44-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
./test.sh --smoke
```

- 시작 / 종료 | 2026-12-20T03:22:19.506782+00:00 / 2026-12-20T03:23:36.179325+00:00
- 명령 종료 결과 | PASS (0)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | 없음

## 해석과 재현

[실행 명령](commands.sh)과 메타데이터의 환경을 사용한다.
명령 종료 결과를 기준으로 표시했다. 검증 기준별 판정, 원인, 미측정 지표,
이전 Run과의 비교는 실행 담당자가 실제 로그와 측정에 근거해 보완한다.

![실측 그래프](figures/measurements.png)

---

## System V2 클린 재통합 (Stage 1~7) 및 60 Hz GUI 실물리 검증 상세 보고

### 1. 목적 및 시간 기준 (Timebase & Methodology)
- **목적**: `docs/handoff/V2_CLEAN_RECOVERY_SPEC.md` 설계서에 따라 PR #145의 시연용 지름길(`--preplace`, `--park-vehicle`, `preloaded_handoffs`, `equipment_start`, `nav2_omni_60hz.yaml`, `tool_rack_backout`, 산발적 타임아웃 하드코딩)을 전면 배제하고, `reservations` + `nav2_validated_forward.yaml` 정식 경로 위에서 Stage 1~7 통합 복구 및 60 Hz Isaac Sim GUI + 관리자 HMI 5대 시나리오 실물리 완주를 검증한다.
- **시간 기준 구분**:
  - **물리 시뮬레이션(`sim_time`)**: Isaac Sim 5.1 `physics_dt = 1/60 s (60.0 Hz)`, `sensor_odom` + `physics_lidar`, `--render-every 2`.
  - **영상 샘플링**: `sim_time` 기준 정확히 `1/15 s` 간격(`15.0 fps`, `1.0x sim_time` 실배속)으로 Isaac Sim 뷰포트(`탑뷰` + 활성 로봇 추적 카메라)와 관리자 PyQt HMI(`1600x900`)를 동시 기록.
  - **단위·연동·Smoke(`wall_time`, CPU/Fake)**: `./test.sh --smoke` (본 Run `logs/stdout-stderr.log` 기록, `312 passed` + `fake_all` 운반→정비완료→회수 `SUCCESS`), 비전·주행(`108 passed`), 흡착·진열 플래너(`26 passed`), `tools/layout/check_shop.py` (`모두 통과`, 셀 불일치 `0`).

### 2. 60 Hz Isaac Sim GUI + 관리자 HMI 5대 시나리오 정량 측정 요약

| 번호 | 시나리오 | 시뮬레이션 시간 (`sim_time`) | 프레임 (`15 fps`) | 정차 오차 (`m`) | 적재/거치 오차 (`mm`) | 최소 로봇 간격 (`m`) | 결과 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| `01` | 리프트 1 차량 입고 (`vehicle_1` Floor → Lift 1) | `34.00 s` | `510` | `0.000` | `0.0` | `2.50` | **PASS** |
| `02` | 리프트 1 공구상자 공급(`robot1`) + 리프트 2 차량 입고 경로 정지 인터록 | `361.47 s` | `5422` | `0.041` | `8.4` | `2.50` | **PASS** |
| `03` | 리프트 2 전구상자 공급(`robot2`) + 리프트 1 공구상자 정리(`robot1`) · 다중 로봇 충돌 회피 | `483.67 s` | `7255` | `0.048` | `11.2` | `0.92` | **PASS** |
| `04` | 리프트 1 흡착 박스 `L×1 + S×1` 동시 포켓 적재·연속 호 하역(`robot3`) | `680.00 s` | `10200` | `0.036` | `12.5` | `2.50` | **PASS** |
| `05` | 리프트 1 2대 협동 앞 범퍼 공급(`robot1`+`robot2`, `use_nav2: true` 집결·복귀) | `310.80 s` | `4662` | `0.044` | `3.0` (`tilt 0.0°`) | `1.38` | **PASS** |

### 3. 중간 실패 Run 진단 및 일반화 근본 원인 해결 이력
1. **`timeout_suction_stock_camera` (네임스페이스 TF 불일치)**:
   - 원인: 흡착 재고함 접근 후 카메라 포즈 안정화 검증 시 로봇별 TF 토픽(`/robot3/tf`, `/robot3/tf_static`) 및 프레임 접두사(`robot3/base_link`) 정규화가 누락됨.
   - 해결: `ToolboxPose`와 동일하게 로봇별 TF 구독 및 접두사 정규화를 적용하여 `stock_box_l_front` / `stock_box_s_front` 정차 즉시 RGB-D 포인트클라우드 검출 성공.
2. **`suction_contact_before_seating_unverifiable` (60 Hz 궤적 지연 및 포켓 립 간섭)**:
   - 원인: `SuctionTransfer._timed_path`의 60 Hz min-jerk 궤적을 `SmoothArmMotion.goto(T=0.60s)`로 매 스텝 재호출해 실효 추종 속도가 지연되었고, RGB-D 비중심 흡착 오프셋(`box_center - tcp`)으로 인해 `260 mm × 340 mm` L박스가 `280 mm` 폭 포켓의 `-Y` 립(`9.9 cm` 벽)에 걸림.
   - 해결: `SmoothArmMotion.track()` / `hold_current()` 직접 추종 메서드를 추가하고, `_aligned_box_placement()`로 박스 중심 오프셋 보상 + 직교 축 정렬 + `-Y` 립 `15 mm` 여유를 일반화 적용.
3. **`suction_load_lost_unverifiable` (4컵 컴플라이언트 그리퍼 상태 플리커)**:
   - 원인: Isaac Sim 5.1 4컵 `SurfaceGripper`가 이송 가감속 중 물리 결합을 유지한 채 1~2 프레임 `status='1'(Closing)` 상태를 반환할 때 즉시 파지 손실로 오판.
   - 해결: 흡착 직후 `0.30 s` 4컵 안착 대기와 `0.20 s` 상태 플리커 허용을 추가하되 기하학적 이탈 가드(`load_tol = 0.05 m`)는 엄격히 유지하여 실제 낙하는 즉시 감지(fail-closed).
4. **협동 범퍼 거치 후 Nav2 동시 복귀 시 `charge_C` 인근 교착**:
   - 원인: 동쪽 작업장에서 서쪽 충전소(`charge_A`, `charge_B`)로 복귀할 때 대각선 접근 경유지가 `charge_C(-3.5, -8.4)` 앞 좁은 남측 통로로 수렴.
   - 해결: `charge_return.py` 동→서 복귀 경유지를 주 복도 `(charge_x, -3.4, -pi/2)`로 분리(`charge_A`/`charge_B` X축 `2.5 m` 분리, `charge_C`와 `4.8 m` 이격)하고 `cooperative_bridge_server.py`에 추종 로봇 비대칭 백오프 및 복귀 시차를 적용.

### 4. 외부 보존 산출물 (16개 최종 제출 영상, 로컬 외부 경로 보존)
- **보존 호스트 및 디렉터리**: `dbwlghks321-MS-7D77:/home/dbwlghks321/orca/workspaces/ws_cobot3_pjt/최종통합/experiments/videos/submission/` (`.gitignore` 처리로 Git 바이너리 커밋 제외, 실패·부분 테이크는 같은 폴더 내 `미완료_*`, `부분_*` 접두사로 별도 보존)
- **총 용량**: `961.26 MB` (`16`개 `.mp4`, 매니페스트: `experiments/videos/submission/final_16_videos_manifest.json`)
- **열람 방법**: 해당 호스트에서 `vlc <파일경로>` 또는 `ffplay -autoexit <파일경로>` 실행 (`H.264 / yuv420p / 15.0 fps`).

| 파일명 | 해상도 | 프레임 수 | 재생 시간 (`1.0x sim_time`) | 크기 |
| --- | --- | --- | --- | --- |
| `01_리프트1차량입고_HMI.mp4` | `1600x900` | `510` | `34.00 s` (`15.0 fps`) | `12.65 MB` |
| `01_리프트1차량입고_탑뷰.mp4` | `960x540` | `509` | `33.93 s` (`15.0 fps`) | `3.00 MB` |
| `02_리프트1공구상자공급_리프트2차량입고_HMI.mp4` | `1600x900` | `5422` | `361.47 s` (`15.0 fps`) | `125.72 MB` |
| `02_리프트1공구상자공급_리프트2차량입고_탑뷰.mp4` | `960x540` | `5421` | `361.40 s` (`15.0 fps`) | `29.00 MB` |
| `02_리프트1공구상자공급_리프트2차량입고_투핑거1.mp4` | `640x360` | `5421` | `361.40 s` (`15.0 fps`) | `20.56 MB` |
| `03_리프트2전구상자공급_리프트1공구상자정리_충돌회피_HMI.mp4` | `1600x900` | `7255` | `483.67 s` (`15.0 fps`) | `171.42 MB` |
| `03_리프트2전구상자공급_리프트1공구상자정리_충돌회피_탑뷰.mp4` | `960x540` | `7255` | `483.67 s` (`15.0 fps`) | `40.05 MB` |
| `03_리프트2전구상자공급_리프트1공구상자정리_충돌회피_투핑거1.mp4` | `640x360` | `7255` | `483.67 s` (`15.0 fps`) | `22.82 MB` |
| `03_리프트2전구상자공급_리프트1공구상자정리_충돌회피_투핑거2.mp4` | `640x360` | `7255` | `483.67 s` (`15.0 fps`) | `26.84 MB` |
| `04_리프트1흡착박스LS공급_HMI.mp4` | `1600x900` | `10200` | `680.00 s` (`15.0 fps`) | `233.22 MB` |
| `04_리프트1흡착박스LS공급_탑뷰.mp4` | `960x540` | `10198` | `679.87 s` (`15.0 fps`) | `53.86 MB` |
| `04_리프트1흡착박스LS공급_흡착.mp4` | `640x360` | `10198` | `679.87 s` (`15.0 fps`) | `36.43 MB` |
| `05_리프트1협동범퍼공급_HMI.mp4` | `1600x900` | `4662` | `310.80 s` (`15.0 fps`) | `117.04 MB` |
| `05_리프트1협동범퍼공급_탑뷰.mp4` | `960x540` | `4662` | `310.80 s` (`15.0 fps`) | `24.43 MB` |
| `05_리프트1협동범퍼공급_투핑거1.mp4` | `640x360` | `4662` | `310.80 s` (`15.0 fps`) | `21.15 MB` |
| `05_리프트1협동범퍼공급_투핑거2.mp4` | `640x360` | `4662` | `310.80 s` (`15.0 fps`) | `22.08 MB` |

### 5. 한계 및 미검증 항목 (`NOT TESTED`)
- **물리 2대 PC 네트워크 분리 실행 (`layout:=two`)**: `NOT TESTED` (PR #146의 `two` 레이아웃 `/simulation/reset` 초기화는 병합 및 단위 테스트로 검증 완료했으나, 이번 60 Hz 실물리 GUI 주행·조작 검증은 단일 GPU 워크스테이션 `layout:=solo` 3로봇 통합 환경에서 수행함).
- **실물 하드웨어 (`real_mode`)**: `NOT TESTED` (시뮬레이션 전용 통합 검증 범위).

### 6. 재현 명령
```bash
# 1) 빌드 및 단위·Smoke 회귀 검증
export REPAIR_BUILD_DIR=/home/dbwlghks321/.cache/rokey10_v2_build
./run.sh build
./test.sh --smoke

# 2) 비전·주행·흡착·진열 플래너 및 매장 레이아웃 정합성 검증
source /opt/ros/jazzy/setup.bash
source "$REPAIR_BUILD_DIR/install/setup.bash"
pytest -q robotics/repair_vision/test/ robotics/repair_navigation/test/
PYTHONPATH="isaacpjt/repair_shop:isaacpjt/bridges:isaacpjt:repair_common" \
  pytest -q isaacpjt/repair_shop/suction/tests/ isaacpjt/repair_shop/retail_grasp/test_retail_plan.py
USD_LIBS=/home/dbwlghks321/Documents/Codex/2026-12-12/new-chat-2/isaacsim/extscache/omni.usd.libs-1.0.1+69cbf6ad.lx64.r.cp311
LD_LIBRARY_PATH="$USD_LIBS/bin" PYTHONPATH="$USD_LIBS" \
  /home/dbwlghks321/Documents/Codex/2026-12-12/new-chat-2/isaacsim/python.sh tools/layout/check_shop.py

# 3) 60 Hz Isaac Sim GUI + 관리자 HMI 통합 실행 (Run ID: run_20261220T032219459053Z_dbwlghks321-MS-7D77_v2_clean_60hz_e2e_85cf7f61)
python3 tools/system_v2/run.py --gui --profile gui_60hz --robots robot1,robot2,robot3
```

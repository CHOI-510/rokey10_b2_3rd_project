# 공구 인식 물리 파지 → 베이스 위 트레이 안착 (Isaac Sim 5.1)

로봇이 정지한 상태에서 손목 D455 RGB-D(세그멘테이션 마스크 + Depth)로 작업대(0.80 m 등 임의 높이 평판) 위 공구를 인식하고,
**실제 물리 파지(`attach`/`teleport` 없음)** 로 집어 로봇 베이스 상판 트레이에 놓고 퇴각한다.

| 파일 | 역할 |
|---|---|
| `perception_grasp.py` | 런타임 하드웨어 구성(UR 받침대 · 베이스 트레이 · 테이퍼 고무패드), RGB-D 인식, 위/옆 파지 후보 생성, 전 구간 경로 사전 충돌 검사, 힘 제어 상태 기계(집기 → 운반 → 놓기 → 퇴각) |
| `physics_collision.py` | 로봇 자기충돌 및 손목 카메라 콜라이더 설정, 실행 중 실시간 접촉 감시(`CollisionAudit`, 예상 밖 접촉 0건 강제), 바닥 관통 측정 |
| `convex_clearance.py` | 그리퍼 · 손목 카메라와 팔 링크 사이 볼록 형상 최소 거리(GJK). 경로 사전 검사에 사용 |
| `grasp_profiles.yaml` | 3품목 공통 하드웨어 기본값(테이퍼 고무패드 · mimic 감쇠) 및 품목별 파지 방식/힘 설정표 |
| `run_case.sh` | Isaac Sim Python 실행 래퍼 (`ISAAC=<경로>`, `PG_GUI=1` 로 GUI 실행 가능) |

기존 `../grasp_standalone.py`, `../arm_motion.py`, `../grasp_diag.py` 를 그대로 사용한다.

---

## 1. 준비 (환경변수)
- 팔 전방 장착 USD: `../tools/make_robot_layout_usd.py` 로 공식 USD에서 생성한 `environment_setting_robot1_nav_05_front_arm.usd`
  - 경로 변경: `COBOT3_FRONT_ARM_USD=<경로>`
- 소켓렌치 · 드릴 에셋(seg13): `COBOT3_SEG13_ASSET=<asset 폴더>` (스패너는 레포 내 `repair_equipment/asset` 사용)
- Isaac Sim 경로: `ISAAC=<isaacsim 폴더>`

---

## 2. CAD / 런타임 하드웨어 구성 (원본 팀 USD 무수정)

본 모듈은 원본 팀 USD를 직접 수정하지 않고, **전방 팔 USD + 실행 시 메모리(세션/루트 레이어) 구성** 으로 동작한다.
추후 통합 시 아래 치수 그대로 팀 USD/URDF에 영구 반영할 수 있다.

1. **전방 팔 배치 & 손목 카메라 (`make_robot_layout_usd.py` 기반)**
   - `mid_mount_joint`: 차체 중심 `(0, 0, 0.06)` → 앞쪽 **`(+0.25, 0.0, 0.06) m`** 이동 (차체 뒤쪽 상판에 트레이 공간 확보)
   - `WristD455`: `/World/robot1/d455_mount_link/WristD455` 에 `(0, 0, 0.015) m` 장착 (URDF `d455_optical_joint` 일치)
2. **UR10e 받침대 라이저 (`--arm-raise 0.25`, `build_arm_pedestal`)**
   - 0.80 m 작업대(ToolTable 높이)에서 수직/비스듬 관측 시 손목 D455–forearm 간섭을 피하고 작업 공간을 확보한다.
   - `ur_base_joint` `localPos0.z += 0.25 m`, `ur_base_link` 하위 강체 초기 높이 `+0.25 m`.
   - 실물형 구조 (총 높이 `0.247 m`, UR 베이스 밑면과 `3 mm` 간격):
     - 하부 강판 플레이트 `0.24 × 0.24 × 0.015 m` + 볼트 4개
     - 알루미늄 압출 기둥 `0.14 × 0.14 × 0.217 m` (T-슬롯 표현)
     - 삼각 보강 거싯 4개 (`0.045 × 0.090 × 0.010 m`, `convexHull` 충돌체)
     - 상부 어댑터 플랜지 `Ø0.20 × 0.015 m` (UR10e 베이스 Ø190 mm 대응)
3. **베이스 상판 트레이 (`--tray-mount base`, `build_base_tray`)**
   - 차체 좌표 중심 `(-0.20, 0.0) m`, `top_link` 윗면 위 `+2 mm` 띄움.
   - 별도 강체(`/World/items/place_tray`, 질량 `1.0 kg`)를 `chassis_link` 에 `FixedJoint`(`excludeFromArticulation=True`)로 장착.
   - 치수: 외곽 `0.40 × 0.52 m`, 벽/바닥 두께 `8 mm` (내부 유효 `0.384 × 0.504 m`), 벽 높이 `35 mm` (5개 Box 충돌체).
4. **Robotiq 2F-140 공용 테이퍼 고무패드 (`grasp_profiles.yaml` 기본값)**
   - 3품목 모두 **단일 하드웨어** 로 동작한다 (`pad_model: rubber`, `pad_cap: taper`, `cap_layer: 0.002`, `cap_taper: 0.003`).
   - 기존 좌/우 패드 안쪽 면에 상단 `2 mm` → 손끝 `5 mm` (추가 테이퍼 `3 mm`, 약 `2.5°`) 사다리꼴 `convexHull` 고무패드 부착 — 파지 시 4절 링크 mimic 처짐으로 손끝이 미세하게 벌어지는 현상을 보정한다.
   - 재질: `μs = 1.0`, `μd = 0.9`, `combine = max`, 비틀림 패치 반경 `10 mm` (`min 5 mm`), 손끝 mimic 강성/감쇠 세션 적용(`--mimic-freq 25000`, `mimic_damping: 0.7`).

---

## 3. 파지 파이프라인 요약

1. **관측 (`observe`)**: `--start-home` 으로 첫 물리 스텝 전에 팔을 접고, 0.80 m 작업대 예에서는 `--home-pan 180`으로 작업대 반대쪽을 시작 및 복귀 자세로 사용한다. `--obs-tilt` · `--obs-joint` 로 작업대 상판을 비스듬히 관측(관절 공간 `joint_chain` 사전 충돌 검사).
2. **인식 (`capture` · `perceive`)**: 손목 D455 RGB-D + 세그멘테이션 마스크로 공구 3D 점군 및 작업대 평면 높이(`z_bottom_world`) 추출.
   - **위 잡기 (`spanner`, `socket_wrench`)**: PCA 주축 따라 슬라이스 탐색 → `plane_aware` 로 닫힘 호 손끝-상판 여유 확보 + 질량중심(COM) 인접 후보 선택.
   - **옆 잡기 (`drill`)**: 1차 위 촬영으로 위치·긴축·앞뒤 파악 → 2차 측면 촬영(`observe_side`) 세그멘테이션 실루엣에서 몸통과 배터리 사이의 '목(손잡이)' 자동 추출.
3. **전 구간 경로 사전 검사 (`plan_base_transfer`)**: 들기 → 상승(`carry_z` 는 트레이 위 여유와 인식된 작업대 높이 `+0.10 m` 중 큰 값으로 자동 설정) → 회전 운반(`swing`, 옆 잡기는 `±90°` 우선 탐색) → 하강(`lower`) → 퇴각(`retreat`, `back_wide`/`back`/`short`/`diag` 순차 탐색) → 홈 복귀(`swing_back`)까지 차체 · 트레이 · 받침대 · 잡은 물체 점군 프리즘 · 팔 자기충돌(GJK)을 사전 검증한다.
4. **실제 물리 파지 및 안착**: 힘 제어 서보(`force`)로 목표 법선력(스패너 30 N, 소켓 45 N, 드릴 35~65 N 유연 접촉)을 유지하며 들어 올려 2초 유지 후 트레이에 안착하고 퇴각한다. 전 구간 `CollisionAudit` 이 예상 밖 접촉을 실시간 감시한다.

---

## 4. 통합 기준 실행 예 (0.80 m 작업대 + UR 받침대 +0.25 m)

```bash
cd isaacpjt/repair_shop/perception

# 공통 옵션 (0.80 m 작업대 · UR 받침대 +0.25 m · 공용 테이퍼 고무패드 · 베이스 트레이)
COMMON="--tray-mount base --support flat --support-height 0.80 --arm-raise 0.25 \
  --start-home --home-pan 180 --obs-tilt 30 --obs-dist 0.42 --obs-joint --mimic-freq 25000 \
  --swing-speed 0.5 --empty-speed 1.5 --place-at tray --timeout 800"

# 1) 스패너 (위 잡기 · 30 N, mimic 2500 Hz)
./run_case.sh --item spanner $COMMON --offset -0.03 0.04 --dyaw -40 --mimic-freq 2500

# 2) 소켓렌치 (위 잡기 · 45 N)
./run_case.sh --item socket_wrench $COMMON --offset -0.03 0.04 --dyaw -40

# 3) 드릴 (옆 잡기 · 35~65 N 유연 접촉)
./run_case.sh --item drill $COMMON --offset -0.03 0.04 --dyaw 0

# GUI로 확인하려면 앞에 PG_GUI=1 추가 (자동 실행 · 완료 후 20초 창 유지)
PG_GUI=1 ./run_case.sh --item socket_wrench $COMMON --offset -0.03 0.04 --dyaw -40
```

---

## 5. 검증 상태

IsaacSim16에서 180° 홈과 스패너 2500 Hz로 0.80 m 작업대에서 트레이 안착까지 1회 통과했다. 25000 Hz에서는 하강 중 접촉이 끊겨 낙하했고, 하강 속도 0.12 m/s에서도 재현됐다. 소켓렌치와 드릴은 이번 환경에서 미검증이다. [회귀 검증 기록](../../../experiments/pr35_grasp/comparison_report.md)

### 기존 작성자 결과 (2026-12-14)

- **스패너 (0.80 m + 받침대 +0.25 m)**: **PASS (3/3 재현)** — 예상 밖 접촉 0, 들기 150 mm, 안착 기울기 1.3°.
- **소켓렌치 (0.80 m + 받침대 +0.25 m)**: **PASS (4/4 재현)** — 예상 밖 접촉 0, 손 안 회전 2.2°, 안착 기울기 5.6°.
- **드릴 (0.80 m + 받침대 +0.25 m)**: 인식(오차 1.76 cm) → 경로 계획(45 s) → 들기(17.2 cm) → 운반 → 트레이 수직 안착(기울기 1.14°)까지 동작 확인.
  - **알려진 한계**: 공용 테이퍼 고무패드(양쪽 최대 +10 mm) 장착 시 열린 간격(118.5 mm)과 드릴 모터 몸통(113 mm) 사이 여유가 5.5 mm로 좁아, 운반/퇴각 중 `inner_knuckle` 미세 스침(1~3 tick, `0.033 N·s`)이 간헐적으로 발생할 수 있음. 통합 시 그리퍼 핑거/패드 CAD 설계에서 상부 패드 여유를 확보하면 해소 가능.

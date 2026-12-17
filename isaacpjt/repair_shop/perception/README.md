# 평판 물체 집기 → 베이스 위 트레이에 놓기 (Isaac Sim 5.1)

> [PR #51 통합 상태](../../../docs/PR51_BASELINE.md) · [실행 매뉴얼](../../../docs/PR51_RUNBOOK.md)

로봇이 정지한 상태에서, 손목 D455 의 RGB-D(마스크/Depth)로 평평한 상판 위 공구를 인식한다.
그다음 실제 물리 파지(attach/teleport 없음)로 집어서 로봇 베이스 상판에 고정된 트레이에 놓고 퇴각한다.

| 파일 | 역할 |
|---|---|
| `perception_grasp.py` | 장면 구성, 인식, 잡기 후보 선택, 경로 사전 검사, 상태 기계(집기 → 운반 → 놓기 → 퇴각), 판정 |
| `physics_collision.py` | 로봇 자기 충돌과 카메라 콜라이더 설정, 실행 중 접촉 감시(예상 밖 접촉이 나오면 즉시 실패), 바닥 관통 측정 |
| `convex_clearance.py` | 그리퍼, 손목 카메라와 팔 링크 사이 볼록 형상 최소 거리(GJK). 경로 사전 검사에 쓴다 |
| `grasp_profiles.yaml` | 품목별 잡는 법 설정 |
| `run_case.sh` | Isaac python 실행 래퍼. `ISAAC=<isaacsim 경로>` 로 바꿀 수 있다 |

기존 `../grasp_standalone.py` 와 `../arm_motion.py` 를 그대로 쓴다.

## 준비
- 팔 전방 장착 USD: `../tools/make_robot_layout_usd.py` 로 만든 `environment_setting_robot1_nav_05_front_arm.usd`.
  경로가 다르면 `COBOT3_FRONT_ARM_USD=<경로>` 를 지정한다.
- 소켓렌치, 드릴 에셋(seg13): 경로가 다르면 `COBOT3_SEG13_ASSET=<asset 폴더>` 를 지정한다. 스패너는 레포의 `facility/repair_equipment/asset` 을 쓴다.
- Isaac Sim 실행 경로: `ISAAC=<isaacsim 폴더>` (기본값은 작성자 PC 경로).

## 베이스 트레이 모드 (`--tray-mount base`)
- 원본 USD 는 고치지 않는다. 실행할 때 메모리 장면에서 트레이를 만든다: 1 kg 강체, 바닥판과 벽 4개의 상자 콜라이더.
  트레이는 `chassis_link` 에 FixedJoint 로 붙고, 상판(`top_link`)과 2 mm 띄운다.
- 트레이 기본값: 베이스 기준 중심 (−0.20, 0) m, 외곽 0.40×0.52 m, 벽 높이 0.035 m.
  `--base-tray`, `--base-tray-size` 로 바꿀 수 있다.
- 잡기부터 홈 복귀까지 전 구간을 실행 전에 검사한다. 대상은 실제로 붙인 트레이, 차체, 받침대, 바닥, 그리고 잡은 물체의 인식 점군이다.
  최소 여유는 볼록 거리 5 mm, 물체 10 mm, 환경 5 mm 이다. 경로가 없으면 실행하지 않고 `base_transfer_blocked_*` 로 끝난다.
- 판정은 실제 트레이 자세 기준으로 한다: 물체 footprint 가 내벽 안에 있는지, 트레이 바닥과 접촉하는지,
  2 s 동안 움직임이 5 mm 이하인지, 기울기가 10° 이하인지, 예상 밖 접촉이 0 인지 본다.

## 실행 예 (한 번에 Isaac 하나 · GPU 8 GB)
```bash
cd isaacpjt/repair_shop/perception
# 스패너: PASS 확인된 조건
./run_case.sh --item spanner --tray-mount base --support flat --plane-aware --grip-fixed-n 25 \
  --offset -0.03 0.04 --dyaw -40 --timeout 800 --place-at tray
# 결과: $EXPERIMENT_RUN_DIR/artifacts (기본 /tmp/pgrasp_run/artifacts) 의 result.json · stdout.log
# GUI 로 보기: run_case.sh 대신 "$ISAAC/python.sh perception_grasp.py <인자>" (--headless 없이) 실행 후 Play
```

## 현재 상태 (2026-12-13)
- **스패너: PASS.** 집기, 운반, 트레이 안착, 퇴각, 홈 복귀까지 성공. 예상 밖 접촉 0, 트레이 바닥과 실제 접촉, 기울기 1.8°.
- **소켓렌치: 아직 실패.**
  - 평판에서 바로 잡으면 운반 중 손 안에서 돌아 떨어진다. 손가락 끝 호 때문에 패드 아래 가장자리로만 잡히기 때문이다.
  - 상판 가장자리로 밀어 위아래로 잡는 방식(`--edge-regrasp`)은 운반 경로를 찾는 중이다.
- **드릴: 아직 실패.**
  - 옆 잡기와 손목 카메라-팔 충돌 회피는 해결했다.
  - 트레이로 가는 경로는 swing과 lower까지 통과한 후보를 찾았고, 지금은 retreat 단계에서 막혀 있다.

## 0.80 m 작업대 스패너 (명시적 선택)

기존 실행 명령과 공용 YAML의 기본값은 위와 동일하다. `--spanner-080`은 스패너 전용으로 0.80 m 평판과 베이스 트레이, +0.25 m UR 받침대, 테이퍼 고무패드(2→5 mm), mimic 2500 Hz 및 감쇠비 0.7을 적용한다. 첫 물리 스텝 전에 어깨를 180° 돌린 홈 자세를 설정한다. 팔은 30° 기울여 관측한 뒤 기존 접촉 감사 및 트레이 안착 판정에 따라 운반하고 같은 홈으로 복귀한다. 검증에서 명시한 스패너 파지력은 30 N이다.

```bash
./run_case.sh --item spanner --spanner-080 --offset -0.03 0.04 --dyaw -40
```

같은 공식 게인·전방 장착 USD 복사본을 `COBOT3_FRONT_ARM_USD`로 지정해 두 명령을 비교한다. 스패너 0.80 m 실행은 고무 패드가 필요하다. 기존 `--pad-model usd`는 일반 실행에서 사용할 수 있다.

## 역방향 파지: 베이스 트레이 → 0.80 m 작업대 (`--pick-from tray --place-at support`)

로봇 베이스 위 트레이에 실린 공구를 손목 D455로 다시 인식하고, 실제 물리 파지로 집어 0.80 m 작업대(책상) 위에 안착·퇴각·홈 복귀까지 수행한다. 기존 기본 명령과 `grasp_profiles.yaml` 기본값, `--spanner-080` 동작은 변경하지 않으며, 모든 역방향·0.80 m 옵션은 명시적 CLI 인자로 활성화한다.

- **핵심 옵션**:
  - `--pick-from tray --place-at support`: 베이스 트레이에서 집어 작업대 상판에 안착 (`--round-trip` 은 `작업대→트레이→작업대` 연속 왕복 모드)
  - `--arm-raise 0.25 --pad-cap taper --cap-layer 0.002 --cap-taper 0.003 --mimic-damping 0.7`: UR 받침대(+0.25 m) 및 공용 테이퍼 고무패드(2→5 mm) 세션 적용
  - `--swing-speed 0.2 --transport-speed 0.1 --empty-speed 1.5`: 50 cm 수직 상승(`raise`) 및 회전 운반(`swing`) 중 원심력/가속도 미끄러짐 방지, 빈손 이동은 고속 유지
- **판정 기준(`support_place_judge` + `CollisionAudit`)**:
  - 물체 3D footprint 전체가 작업대 상판 안쪽, 상판과 실제 물리 접촉(관통 `< -2 mm` 없음), 2초 정지 변위 `≤ 5 mm`, 정지 대비 기울기 `≤ 10°`, 전 구간 예상 밖 접촉 `0건`.

```bash
cd isaacpjt/repair_shop/perception

# 공통 옵션 (베이스 트레이 → 0.80 m 작업대 · UR 받침대 +0.25 m · 공용 테이퍼 고무패드)
COMMON_REV="--pick-from tray --place-at support --tray-mount base \
  --support flat --support-height 0.80 --arm-raise 0.25 --start-home \
  --pad-model rubber --pad-cap taper --cap-layer 0.002 --cap-taper 0.003 \
  --mimic-freq 25000 --mimic-damping 0.7 --obs-joint \
  --swing-speed 0.2 --transport-speed 0.1 --empty-speed 1.5 --timeout 900"

# 1) 소켓렌치 (위 잡기 · 45 N · PASS 확인: 예상 밖 접촉 0 · 기울기 0.3°)
./run_case.sh --item socket_wrench $COMMON_REV --plane-aware --grip-fixed-n 45

# 2) 스패너 (위 잡기 · 45 N · PASS 확인: 예상 밖 접촉 0 · 기울기 0.19°)
./run_case.sh --item spanner $COMMON_REV --plane-aware --grip-fixed-n 45

# 3) 드릴 (옆 잡기 · 35~65 N 유연 접촉 · PASS 확인: 예상 밖 접촉 0 · 기울기 0.0°)
./run_case.sh --item drill $COMMON_REV --tray-item-offset 0.0 0.05 --approach 0.09 \
  --side-strict --strict-clear 0.02 --convex-clear 0.008 \
  --grip-force-init 35 --grip-force-max 65 --finger-stiffness 400 --finger-force-limit 120 \
  --pad-compliant-k 40000 --pad-compliant-d 200 --timeout 1200
```

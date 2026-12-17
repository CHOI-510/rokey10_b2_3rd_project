# PR #116 정차 좌표 인수

기준은 System V2 Draft #112의 `f5a4266`이다. 후보는 #116 `2ad986f`에서 이관한 `repair_common/config/candidates/parking_pr116.yaml` 28개이며, 현재 운영 위치는 `repair_common/config/locations.yaml`에서 읽었다.

## 기준 장면과 map

| 항목 | 측정 기준 | V2 운영 |
| --- | --- | --- |
| USD | `08f062f:isaacpjt/repair_shop/assets/environment_setting_robot1_nav_05.usd` | `isaacpjt/assets/environment/repair_shop/environment_setting_robot1_nav_05.usd` |
| USD SHA-256 | `757a976a04a787769c95a95c430425033d1115844d2f0de705b53dff7feb87ac` | `cba74842ca8698ca1439d94a06b396b6dae2bea5e23468a5a3bd0a59f5dd1878`, Common 카탈로그 일치 |
| 단위와 축 | 1 m/unit, Z-up | 1 m/unit, Z-up |
| 바닥 XY | Floor `[-10,-9]–[20,7]`, ExteriorApron `[20,-7]–[28,1]` m | 동일 |

두 USD의 바닥 기준은 일치하지만 `LargeWarehouse`, `ScrapStorage`, `ToolTable`, `Toolboxes`의 직접 자식 월드 바운드가 달랐다. 바닥 기준 비교는 좌표의 축·스케일 확인에 사용했다. 전체 정차 경로를 옮길 수 있는 장면 동등성이나 AMCL 등록을 뜻하지 않는다. 두 장면 모두 OpenUSD 환경에서 MDL 재질 참조 5개가 해소되지 않았다.

현재 map의 위치 `x,y` 단위는 m, `yaw`는 rad다. `shop.yaml`과 `shop_collision.yaml`의 해상도는 0.05 m/cell, 원점은 `[-21,-13,0]`, 이미지 크기는 1000×520이다. `shop`은 레이저 평면 지도, `shop_collision`은 높이 범위 안전 지도다. 공통 Nav2 footprint 1.04×0.84 m를 각 위치의 yaw로 회전해 지도 셀과 교차 검사하고, 운영 USD에 메모리로 조립한 정리대·범퍼 거치대·리프트 등 투영 폴리곤 5,414개와 비교했다. USD 수치는 투영 다각형의 분리축 여유이며 3D 팔·적재물의 실제 여유와는 별개다.

## 정적 판정과 현장 검증

- **보류 1개** · `coop_stage_leader`는 현 위치에서 4.10 m 이동한다. 레이저 지도 14셀과 안전 지도 18셀에 겹쳤고, 운영 USD의 후방 범퍼 보관 선반 충돌체와 투영 간섭 약 0.059 m가 확인됐다. `coop_stage_follower`도 4.10 m 이동하며 정적 여유가 약 0.035 m다. 두 후보를 기존 협동 운반에 넣기 전에 페어 접근 경로와 적재 형상을 함께 검토한다.
- **정적 통과 27개** · 후보 포즈에서 두 지도 점유·미확정 셀 또는 USD 투영 겹침이 검출되지 않았다. 아래 팔 접근·정차·예약 검증은 모두 현장 조건이다. `stock2`는 운영 좌표가 없는 유일한 신규 키다.
- 좌표별 기존값, 후보값, 평면 이동·회전량, 두 지도 점유 수, 운영 USD 근접 형상을 [CSV](parking.csv)와 [JSON](parking.json)에 남겼다.

| 구역 | 변화와 현장 확인 |
| --- | --- |
| 충전소 A/B/C/D | 0.40–0.50 m 이동. 네 곳 모두 아래 벽 투영 여유가 0.48 m에서 0.08 m로 감소했다. 각 로봇의 스폰·AMCL 초기 자세, 수납 상태, 회전 이탈과 동시 출발을 확인한다. |
| 공구정리대 `tool_rack`, `tool_rack_2` | 1.31–1.54 m 이동. 후보에서 운영 상판까지 투영 여유 약 1.68 m. 기존 별도 `toolbox_scan`은 후보 대상이 아니다. 공급은 정면 RGB-D/Detect, 상부 관측·파지, 반환은 `rack` 프리셋을 사용하므로 카메라 시야와 팔 접근을 기존 정차점 기준으로 다시 확인한다. |
| 판매대 | `retail_shelf`, 대기, 검색 시작이 1.15–1.19 m 이동. 선반·물품 깊이, 탐색 시작점에서 인식 범위, 3클래스 모델과 실제 파지 접근을 확인한다. |
| 창고 | `stock`과 대기점이 1.75–1.92 m 이동. `stock2`는 예약·품목 공급점에 등록돼 있지 않다. robot3 흡착 대상의 높이, 부착·해제, 트레이 이송 및 선반과의 도달성 검증이 필요하다. 흡착 독립 시험 결과를 운영 PickPlace 완료로 사용하지 않는다. |
| 작업대·리프트 | `lift_1_tray`, `lift_2_tray`는 약 1.75 m 이동하고 yaw가 약 −90° 변한다. 대기점도 2.86–2.99 m 이동한다. 현 위치 기준 사선 관측과 빈자리 배치의 상승·해제 IK, 차량·리프트 동작 구간, 보닛·주입 프리셋 정렬을 각각 확인한다. |
| 범퍼 거치대 | 픽업 리더·팔로워는 위 보류 조건을 먼저 해결한다. 수령 측 `bumper_rack_park_1/2`는 각 1.12 m 이동한다. 수령 거치대와 로봇·범퍼 전체의 swept footprint, 예약과 협동 제어권을 확인한다. |
| 폐기·대피 | 폐기장은 0.20–0.28 m, 대피점은 1.49–1.50 m 이동한다. 폐기 프리셋 도달, 대피 후 통로 점유·복귀와 예약 충돌을 확인한다. |

교육장에서는 우선 기존 운영 좌표를 유지한다. 후보 단일 포즈의 확인 순서는 정적 점유 → AMCL 등록 → 실제 수납 상태로 정차·이탈 → 해당 물품의 관측·도달성 → 예약 및 인접 로봇 검증이다. 원본 USD 참조는 선택적으로 같은 상대경로 구조로 내보낸다.

```bash
measurement="$(mktemp -d)"
git archive 08f062f isaacpjt repair_equipment/asset | tar -x -C "$measurement"
python3 tools/training_handoff/check_parking.py \
  --measurement-usd "$measurement/isaacpjt/repair_shop/assets/environment_setting_robot1_nav_05.usd" \
  --csv /tmp/pr116-parking.csv > /tmp/pr116-parking.json
```

OpenUSD·NumPy·Pillow·PyYAML이 필요하다. 과거 Git 객체가 없으면 동일 경로 구조를 갖춘 팀 보관본을 사용한다. USD가 없는 PC에서는 플래그 없이 지도 검사만 재현할 수 있다. 실제 Isaac, 이동 경로, 팔 IK, 연동 설비 및 운영 좌표 채택은 **NOT TESTED**다.

## 협동 집결 대체안

운영 `compute_adaptive_flank_goals`의 명목 도킹점은 leader `[-8.49,2.48,1.570796]`, follower `[-6.01,2.48,1.570796]`이다. 전후 접근 방향을 유지하고 2.48 m 간격인 쌍을 동일 setback으로 뒤로 이동시켰다. 회전 때에는 footprint의 외접 다각형, 접근에서는 회전 없는 직선 swept polygon을 각각 검사했다.

가장 가까운 통과 집결안은 0.55 m 뒤의 leader `[-8.49,1.93,1.570796]`와 follower `[-6.01,1.93,1.570796]`다. 집결 위치에서 두 차체는 회전 다각형까지 예약 rect 안에 들고 USD 투영 최소 여유는 0.408 m다. 명목 도킹까지의 양쪽 스윕은 안전 지도와 겹치고 `bumper_route_west` 예약 rect를 벗어난다. 팔 IK와 실제 범퍼 자세·접촉·적재 이송도 미확인이다. 따라서 **집결 후보만 기록하고 안전한 전체 접근안으로 채택하지 않는다.** 재현은 앞 좌표 명령에 `--coop-pair`를 추가한다. [정량 결과](parking.json)

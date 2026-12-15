# repair_equipment · 장비 서버

> 기준: PR #75 브랜치 `fix-new-items-integration` (`425a7c1`). 구현 · 검증 상태는 [로드맵 「지금까지」](../docs/ROADMAP.md#지금까지). [PR #51 통합 상태](../docs/PR51_BASELINE.md) · [실행 매뉴얼](../docs/PR51_RUNBOOK.md)

상엽 · PC A. 리프트 1 · 2 · 차량의 `EquipmentTask` 서버. 관제가 GUI · CLI 명령을 검사한 뒤 부른다. 계약 · 규칙 전체는 [장비 문서](../docs/EQUIPMENT.md).

| 실행 파일 | 역할 |
|---|---|
| `fake_equipment_server` | `equipment.yaml` 으로 명령 검사 · `duration_sec` 동안 phase 피드백 후 성공 (`fail:=true` 면 실패) |
| `equipment_bridge_server` | 액션 ↔ `/<장비>/equip_cmd` · `equip_result` 문자열 번역 → Isaac `equipment_link.py` 가 실제로 움직임 |

```bash
ros2 launch repair_equipment fake_equipment.launch.py                  # 전부 fake
ros2 launch repair_equipment fake_equipment.launch.py real:=lift_1,lift_2   # 리프트만 Isaac
# pc_a.launch.py 는 전부 bridge 로 기본 포함 (equipment:=false 로 끔 · use_fake:=true 면 fake)
ros2 run repair_control cli equip lift_1 raise
```

## Isaac Sim 차량 리프트 데모 (단독 검증 · 설정 코드는 `isaacpjt/repair_shop/lift_setup.py`)

Isaac Sim 5.1에서 `repair_equipment/repair_world_12.11.usd`를 열고 **Play**를 누르면 Sonata가 리프트 패드에 지지된 상태로 올라간다. **Stop → Play**로 반복할 수 있다. `LiftPrismaticJoint`의 Linear Drive Target Position은 0~0.45 m 범위에서 조정한다.

설정을 다시 적용하고 상승량을 검증하려면 같은 스테이지에서 Script Editor로 `carlift_test.py`를 실행한다. 검증 스크립트는 스테이지를 저장하고 시뮬레이션을 일시정지하며, 캐리어와 차량의 실제 상승량을 `/tmp/carlift_result.txt`에 기록한다.

스테이지와 함께 받은 `asset/` 및 타이어 에셋 폴더의 상대 위치를 유지한다. 리프트와 Sonata의 재현에 필요한 에셋은 포함되어 있다. 배경 소품인 작업대, 드럼통, 스크랩 컨테이너의 일부 원본 재질 파일은 제공본에 없어 해당 소품의 외형이 다를 수 있다.

## 1차 목표 (12/14) · 상엽

> 12/14 기준 기록이다. 리프트는 Isaac 승강(#22), 차량은 Isaac 입출고 일부(#38)까지 들어왔다. 지금 상태는 [장비 문서](../docs/EQUIPMENT.md) 첫 표.

관제 · GUI · fake · bridge 는 준비돼 있다 (`fake_all.launch.py equipment:=true` 로 버튼까지 동작). Isaac 쪽을 채우면 바로 붙는다.

- [x] 통합 장면에 리프트 2대 (12/12 · 은정): `carlift_test.py` 설정 코드를 `isaacpjt/repair_shop/lift_setup.py` 로 옮기고, run_sim 이 데모 장면 리프트를 Station1 · 2 에 불러옴 · `equipment_link.py` 가 `/lift_N/equip_cmd` 로 올리기 · 내리기
- [ ] **Isaac 에서 확인**: `run_isaac.sh` → Play → `real:=lift_1,lift_2` → GUI 올리기 · 내리기 · 정지 (자리 · 높이 · 차량이 같이 오르는지 · 로봇 주행 영향)
  - Nav2 없이 **웨이포인트 목록**을 따라가는 경로 주행. 로봇 회피는 관제 동선 잠금이 책임지지만, 백업으로 **앞 1 m 안에 로봇 prim 이 있으면 멈춤** 을 넣어 주세요 (차량 `VehicleMotion` 도 같음)
  - 실제 차량 동선 좌표가 정해지면 `locations.yaml` 의 `zones.*.rect` 를 우현님과 같이 교체
- [ ] (여유 되면) 차량 입고 · 출고: Sonata 를 리프트 위로 · 밖으로 (`VehicleMotion`)
- 우선순위: **지환님 파지용 물체 · 놓을 곳 prim 이 먼저** (1차 핵심 경로), 장비는 그다음
- 완료 기준: GUI 버튼으로 Isaac 의 리프트가 실제로 오르내리고, 관제 「장비 상태」 표와 맞는다

[장비 문서](../docs/EQUIPMENT.md) · [docs/MERGE.md 「1차」](../docs/MERGE.md)

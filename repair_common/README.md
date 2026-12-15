# repair_common · 공통 이름과 설정

> 기준: PR #75 브랜치 `fix-new-items-integration` (`425a7c1`). 구현 · 검증 상태는 [로드맵 「지금까지」](../docs/ROADMAP.md#지금까지). [PR #51 통합 상태](../docs/PR51_BASELINE.md) · [실행 매뉴얼](../docs/PR51_RUNBOOK.md)

은정 · PC A/B/C 공통 라이브러리. `names.py`는 절대/상대 ROS 이름, 품목 ID, base frame 생성 규칙을 제공한다. `config_loader.py`는 YAML을 읽어 Python dict 또는 장소의 x·y·yaw를 반환한다.

| 설정 | 소비자와 역할 |
|---|---|
| `locations.yaml` | 관제·화면. 장소, 대기 지점, 작업장, 품목 연계 |
| `robots.yaml` | 관제·화면·PC A launch. 로봇 네임스페이스, 장착(`hardware`: robot1 · 2 `gripper`, robot3 · 4 `suction`), 충전 위치, 배터리 설정 |
| `inventory.yaml` | DB 초기값. 품목 수량·위치·최소치(신규 7종은 0). 운영 수량은 SQLite에 저장 |
| `rmf_policy.yaml` · `rmf_fleet.yaml` · `rmf_topology.yaml` | `rmf.launch.py` · RMF 백엔드. `repair_rmf` pin · Dispatcher 입찰 시간 · 협동 집결 지점(`rmf_policy`), fleet 속도 한계(`rmf_fleet`), nav graph 를 만들 lane 연결(`rmf_topology`) |
| `equipment.yaml` | 관제 · GUI · 웹 · 장비 서버. 리프트 1 · 2 · 차량(car_1 · car_2) · 명령과 대상 · 차량 시작 위치 · 건물 밖 주차 자리 |

`locations.yaml` `items.*.requires` 는 그 품목을 집을 수 있는 장착(`gripper` · `suction`)이며 관제 · GUI · 웹 배정이 `robots.yaml` `hardware` 와 비교한다. 신규 7종 중 공구상자 A · B · 전구박스 · 엔진오일통 · 워셔액통은 `gripper`, 재고박스 소 · 대는 `suction` 이다. `test_config.py` 가 7종 등록과 장착 일치를 검사한다.
`locations.yaml` 추가 항목: `workplaces.*.park` (작업장 옆 대기 칸) · `workplaces.*.lift` (정비구역 리프트) · `scenario.after_deliver` (stay · return) · `scenario.require_vehicle` · `zones` (차량 동선 구역: `rect` · `places` · `label` · **rect 는 임시값**).
`equipment.yaml` 추가 항목: `routes` (명령이 잠그는 구역 · 차량은 리프트별). `test_config.py` 가 구역 이름 · 장소 · 충전소/wait 지점이 동선 밖인지 검사한다.

기본 경로는 설치된 `share/repair_common/config`다. `REPAIR_CONFIG_DIR`로 소스나 시험용 설정을 지정할 수 있다. fake와 real에서 동일한 ID를 사용한다. 장비 계약은 [장비 문서](../docs/EQUIPMENT.md).

```bash
cd ~/3rd_project_ws/src/repair_project
./test.sh
```

상엽·우현과 실제 시뮬레이터 좌표와 TF 규칙을 맞춘다. YAML 참조와 품목 ID 검사를 통과하고, 실제 좌표는 Nav2·Isaac에서도 확인한다.

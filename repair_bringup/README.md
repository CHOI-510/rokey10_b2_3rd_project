# repair_bringup · PC별 launch

> 기준: main `17dd8f8` (#105 병합). 구현 · 검증 상태는 [로드맵 「지금까지」](../docs/ROADMAP.md#지금까지). [PR #51 통합 상태](../docs/PR51_BASELINE.md) · [실행 매뉴얼](../docs/PR51_RUNBOOK.md)

은정 · PC A/B/C 공통. `pc_a`는 `robots.yaml`을 읽어 주행·팔 서버를 로봇별로 띄운다. `pc_b`는 관제·관리자 GUI와 선택 웹을, `pc_c`는 공용 Detect 서버를 띄운다.

## 한 PC = 터미널 하나 (`up.launch.py`)

`repair_common/config/deploy.yaml` 의 배치(layout)대로 이 PC 의 역할만 켠다. 역할: `sim`(Isaac + 장비 + 협동 브리지) · `nav`(로봇별 Nav2 · EKF · move_to) · `arm`(로봇별 팔 작업 서버) · `vision`(Detect) · `control`(관제 · DB · GUI · 웹 · RMF).

| 배치 | GPU A | GPU B | 관제 노트북 |
|---|---|---|---|
| `solo` | 전부 | – | – |
| `two` (기본) | sim · nav · arm · vision | – | control |
| `three` | sim · nav · arm | vision | control |
| `three_nav` | sim · arm | vision · nav | control |
| `three_split` (4 ~ 6대) | sim · nav · arm (robot1~3) | vision · nav · arm (robot4~6) | control |

```bash
# 각 PC 에서 (host 는 deploy.yaml hosts 의 IP 로 자동 · 안 맞으면 host:= 지정)
ros2 launch repair_bringup up.launch.py layout:=three host:=gpu_a     # Isaac 까지 같이 뜸 (isaac:=false 면 따로)
ros2 launch repair_bringup up.launch.py layout:=three host:=gpu_b     # 비전
ros2 launch repair_bringup up.launch.py layout:=three host:=ops       # 관제 · move_backend:=rmf 면 RMF 포함
ros2 launch repair_bringup up.launch.py layout:=solo use_fake:=true isaac:=false   # 노트북 한 대 fake
```

순서는 launch 가 맞춘다: Isaac · 장비 · 관제는 바로 → `wait_ready` 가 `/clock` 과 이 PC 로봇의 `/robotN/scan` 을 확인한 뒤 Nav2 · 팔 서버 · 비전을 켠다 (Isaac 이 다른 PC 여도 같음 · `ready_timeout` 기본 600 s · 실패하면 다음 단계를 켜지 않고 종료). 모든 PC 가 같은 `robots:=` · `ROS_DOMAIN_ID` 를 써야 한다. PC별 `pc_a` · `pc_b` · `pc_c` launch도 사용할 수 있다.

### PC 별 launch (기존)

```bash
ros2 launch repair_bringup pc_a.launch.py fake_manip:=true
ros2 launch repair_bringup pc_b.launch.py web:=true
ros2 launch repair_bringup pc_c.launch.py use_fake:=true
ros2 launch repair_bringup fake_all.launch.py gui:=false
ros2 launch repair_openrmf rmf.launch.py                  # pc_b 대신 · Open-RMF 이동 백엔드
```

`use_fake`로 PC A/C의 서버를 바꿀 수 있고 PC A의 `fake_nav`·`fake_manip`은 각 기능을 따로 지정한다. `fake_all`의 `reset_db` 기본은 true이며 `db_path`로 시험 파일을 지정할 수 있고, `equipment:=true` 면 장비 fake 도 같이 뜬다.
`pc_a.launch.py robots:=robot1,robot2` 로 일부 로봇만 띄운다. 실제 주행이면 `robot.launch.py` 가 Nav2 를 namespace 로 올리고 AMCL 초기 위치를 로봇마다 충전소로 넣는다 (nav2_params 사본 `/tmp/repair_nav2_<ns>.yaml`).
`pc_a` 주요 인자: `sensor_odom`(기본 false · 바퀴 오도메트리 + IMU EKF), `scan_refine`, `cooperative_transport`(협동 브리지), `equipment`(기본 true · 장비 서버 포함), `encounter_yield`. `pc_b`는 기본 관제와 `cooperative_transport`를 제공한다. RMF는 `up.launch.py move_backend:=rmf` 또는 아래 확장 launch로 선택한다.
`rmf.launch.py` 는 RMF Schedule · `repair_rmf` adapter · task_state_relay 와 관제(`move_backend:=rmf`) · GUI 를 함께 띄운다. `zone_lanes:=true`(L3-A), `allocator:=rmf_bid`(L3-B · Dispatcher 추가), `cooperative:=true`(L3-C). 인자 표는 [RMF 실행](../repair_openrmf/RMF_RUNBOOK.md).
Isaac 은 별도 터미널 `run_isaac.sh`. 장비는 `facility/repair_equipment/fake_equipment.launch.py` (`real:=lift_1,lift_2` 면 그 장비만 Isaac bridge). 전체 실행 순서는 [SETUP](../docs/SETUP.md). 완료 기준은 PC별 노드와 namespace를 확인하고 `./test.sh --smoke`를 통과하는 것이다. [통합 절차](../docs/MERGE.md)

# repair_manipulator · 팔

> 기준: main `17dd8f8` (#105 병합). 구현 · 검증 상태는 [로드맵 「지금까지」](../docs/ROADMAP.md#지금까지). [PR #51 통합 상태](../docs/PR51_BASELINE.md) · [실행 매뉴얼](../docs/PR51_RUNBOOK.md)

지환 · PC A. `/robotN/pick_place`는 PICK(품목, Detect의 base frame pose) 또는 PLACE(품목, preset)를 받아 성공 여부를 반환한다. `config/presets.yaml` 은 예전 관절각 방식 자리 (지금 bridge 방식에선 안 씀 · 놓을 곳은 Isaac `sim_config.yaml` 의 `place_targets`).

```bash
ros2 launch repair_bringup robot.launch.py ns:=robot1 use_fake:=true
ros2 action send_goal /robot1/pick_place repair_interfaces/action/PickPlace '{mode: 1, item: part_A, preset: tray}'
# real 팔 서버 + fake 주행
ros2 launch repair_bringup pc_a.launch.py fake_nav:=true
```

Fake는 동작 시간과 실패율을 흉내 낸다. 실제 서버는 PickPlace를 `arm_cmd`로 번역하고 `arm_result`를 기다린다. 유효한 검출 좌표가 있으면 기본 경로는 `pick ITEM X Y Z YAW`를 보낸다. 엄격 관측 검증 옵션 `observed_pick`은 노드 파라미터이며 `pick_cv`를 사용한다. Isaac의 `arm_link.py`와 `arm_motion.py`가 물리 파지, 베이스 트레이 적재, 작업자 책상 하역과 rack 반납을 실행한다.

서버 `timeout` 기본값은 240 s(관제 270 s)다. 접기 실패는 `home_failed`로 응답하며, `timeout` · `timeout_<단계>` · `*_unverifiable` · `stop_unconfirmed` · `home_failed`는 관제가 재시도하지 않는다.

손목 카메라 토픽을 계속 구독하면(bag · rqt) Isaac이 팔을 관측 자세로 보낸다. 주행 · 조작 시험 중에는 상시 구독하지 않는다.
Isaac `sim_config.yaml`에는 공구상자 A·B와 엔진오일·워셔액의 위치 및 접근 설정이 있다. 전구박스는 `missing_item_usd`로 차단되며 재고박스 소·대의 단일 팔 설정은 없다. 흡착 로봇(robot3 · 4)의 pick · place는 `run_sim.py` 가 `suction_grasp_not_implemented` 로 거절한다. 흡착 파지는 별도 시험 스크립트([suction](../isaacpjt/repair_shop/suction/README.md) · #67)에서만 시도했다.
마지막 rack 반납이 timeout으로 끝난 실측이 있다. MoveIt 및 학습 조작 적용은 후속 작업이다.

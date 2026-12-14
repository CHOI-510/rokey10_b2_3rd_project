# repair_manipulator · 팔

> [PR #51 통합 상태](../docs/PR51_BASELINE.md) · [실행 매뉴얼](../docs/PR51_RUNBOOK.md)

지환 · PC A. `/robotN/pick_place`는 PICK(품목, Detect의 base frame pose) 또는 PLACE(품목, preset)를 받아 성공 여부를 반환한다. `config/presets.yaml` 은 예전 관절각 방식 자리 (지금 bridge 방식에선 안 씀 · 놓을 곳은 Isaac `sim_config.yaml` 의 `place_targets`).

```bash
ros2 launch repair_bringup robot.launch.py ns:=robot1 use_fake:=true
ros2 action send_goal /robot1/pick_place repair_interfaces/action/PickPlace '{mode: 1, item: part_A, preset: tray}'
# real 팔 서버 + fake 주행
ros2 launch repair_bringup pc_a.launch.py fake_nav:=true
```

Fake는 동작 시간과 실패율을 흉내 낸다. 실제 서버는 PickPlace를 `arm_cmd`로 번역하고 `arm_result`를 기다린다. 유효한 검출 좌표가 있으면 기본 경로는 `pick ITEM X Y Z YAW`를 보낸다. 엄격 관측 검증 옵션 `observed_pick`은 노드 파라미터이며 `pick_cv`를 사용한다. Isaac의 `arm_link.py`와 `arm_motion.py`가 물리 파지, 베이스 트레이 적재, 작업자 책상 하역과 rack 반납을 실행한다.

실제 드릴 검증에서 양쪽 PICK 이후 접기 실패 로그와 성공 응답이 함께 발생했다. 마지막 rack 반납은 timeout으로 종료됐다. MoveIt 및 학습 조작 적용은 후속 작업이다.

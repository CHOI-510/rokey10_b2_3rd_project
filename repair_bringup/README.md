# repair_bringup · PC별 launch

> [PR #51 통합 상태](../docs/PR51_BASELINE.md) · [실행 매뉴얼](../docs/PR51_RUNBOOK.md)

은정 · PC A/B/C 공통. `pc_a`는 `robots.yaml`을 읽어 주행·팔 서버를 로봇별로 띄운다. `pc_b`는 관제·관리자 GUI와 선택 웹을, `pc_c`는 공용 Detect 서버를 띄운다.

```bash
ros2 launch repair_bringup pc_a.launch.py fake_manip:=true
ros2 launch repair_bringup pc_b.launch.py web:=true
ros2 launch repair_bringup pc_c.launch.py use_fake:=true
ros2 launch repair_bringup fake_all.launch.py gui:=false
```

`use_fake`로 PC A/C의 서버를 바꿀 수 있고 PC A의 `fake_nav`·`fake_manip`은 각 기능을 따로 지정한다. `fake_all`의 `reset_db` 기본은 true이며 `db_path`로 시험 파일을 지정할 수 있고, `equipment:=true` 면 장비 fake 도 같이 뜬다.
`pc_a.launch.py robots:=robot1,robot2` 로 일부 로봇만 띄운다. 실제 주행이면 `robot.launch.py` 가 Nav2 를 namespace 로 올리고 AMCL 초기 위치를 로봇마다 충전소로 넣는다 (nav2_params 사본 `/tmp/repair_nav2_<ns>.yaml`).
Isaac 은 별도 터미널 `run_isaac.sh`. 장비는 `repair_equipment/fake_equipment.launch.py` (`real:=lift_1,lift_2` 면 그 장비만 Isaac bridge). 전체 실행 순서는 [SETUP](../docs/SETUP.md). 완료 기준은 PC별 노드와 namespace를 확인하고 `./test.sh --smoke`를 통과하는 것이다. [통합 절차](../docs/MERGE.md)

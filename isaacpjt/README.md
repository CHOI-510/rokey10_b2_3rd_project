# isaacpjt · Isaac Sim

> [PR #51 통합 상태](../docs/PR51_BASELINE.md) · [실행 매뉴얼](../docs/PR51_RUNBOOK.md)

PC A GPU. `COLCON_IGNORE`가 적용된 별도 Isaac 런타임 영역이다. ROS 2 Jazzy 워크스페이스와 별도 터미널에서 실행한다.

| 담당 | 범위 |
|---|---|
| 상엽 | 장면 · 스폰 (`spawn.py` · `clone_spawn.py`) · 에셋 · 물체와 놓을 곳 prim |
| 지환 | 팔 (`arm_link.py` · `arm_motion.py` · `sim_config.yaml` 의 팔 설정) · 손목 카메라 그래프 |
| 우현 | 주행용 ROS2 그래프 (라이다 · odom · cmd_vel) · `env_usd` |

```bash
cd ~/3rd_project_ws/src/repair_project
isaacpjt/repair_shop/run_isaac.sh        # ~/isaacsim 설치 · 도메인 136 가정. 시스템 ROS 를 source 한 터미널이어도 됨
```

통합 장면과 에셋 USD 는 git 에 있다. 장면 USD 는 병합이 안 되니 고치기 전에 단톡 공지.
지금 되는 것: 통합 장면 열기 · robot1 → robot2~4 복제 spawn · robot1 주행 그래프 · 팔 문자열 브리지 (소환 방식).
1차 목표와 파트별 할 일은 [docs/MERGE.md 「1차」](../docs/MERGE.md). 실행 · 설정 상세는 [repair_shop](repair_shop/README.md).

1차 이후 Isaac 쪽 할 일 (지게차 · 차량 · CCTV 카메라 · MoveIt 용 joint_states/joint_command 그래프): [로드맵](../docs/ROADMAP.md).

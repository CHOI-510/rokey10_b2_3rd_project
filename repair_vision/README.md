# repair_vision · 인식

> [PR #51 통합 상태](../docs/PR51_BASELINE.md) · [실행 매뉴얼](../docs/PR51_RUNBOOK.md)

지환 · PC C. 로봇 4대가 공용으로 쓰는 `/vision/detect`에 로봇 ID와 품목을 보내면 성공 여부와 `robotN/base_link` 기준 PoseStamped를 반환한다.

```bash
ros2 launch repair_bringup pc_c.launch.py use_fake:=true
ros2 service call /vision/detect repair_interfaces/srv/Detect '{robot_id: robot1, item: part_A}'
# real 서비스 scaffold
ros2 launch repair_bringup pc_c.launch.py
```

Fake는 고정 좌표를 반환한다. 실제 서버는 손목 D455의 RGB·Depth·CameraInfo를 구독하고 세그멘테이션 마스크와 깊이로 3D 위치를 추정한다. PCA로 방향을 추정하고 로봇 베이스 기준 PoseStamped를 반환한다. 관제 `driver`는 YOLO `drill`이다. Depth fallback은 품목 식별을 보장하지 않는다.

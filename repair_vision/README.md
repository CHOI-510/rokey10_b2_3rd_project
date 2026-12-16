# repair_vision · 인식

> 기준: main `17dd8f8` (#105 병합). 구현 · 검증 상태는 [로드맵 「지금까지」](../docs/ROADMAP.md#지금까지). [PR #51 통합 상태](../docs/PR51_BASELINE.md) · [실행 매뉴얼](../docs/PR51_RUNBOOK.md)

지환 · `vision` 역할 PC (`two` 배치는 GPU A · `three` 는 GPU B). 모든 로봇이 공용으로 쓰는 `/vision/detect`에 로봇 ID와 품목을 보내면 성공 여부와 `robotN/base_link` 기준 PoseStamped를 반환한다.

```bash
ros2 launch repair_bringup pc_c.launch.py use_fake:=true
ros2 service call /vision/detect repair_interfaces/srv/Detect '{robot_id: robot1, item: part_A}'
# 손목 RGB-D 및 모델을 사용하는 실제 서비스
ros2 launch repair_bringup pc_c.launch.py
```

Fake는 고정 좌표를 반환한다. 실제 서버는 손목 D455의 RGB·Depth·CameraInfo를 구독하고 세그멘테이션 마스크와 깊이로 3D 위치를 추정한다. PCA로 방향을 추정하고 로봇 베이스 기준 PoseStamped를 반환한다. 관제 `driver`는 YOLO `drill`이다. 검출 서버의 `depth_fallback` 기본값은 `off`이며, 켜면 품목 식별을 보장하지 않는다.

신규 분할 모델은 요청 품목별로 선택한다. `toolbox_A/B`는 `toolbox_weights`의 `toolbox_A/B` 클래스, `bulb_box` · `engine_oil` · `washer_fluid`는 `retail_weights`의 동명 클래스를 쓴다. 두 모델 경로는 `pc_c.launch.py`와 `up.launch.py`에서 지정한다. `stock_box_s/l`은 현재 전달된 두 모델에 포함되지 않아 거절한다. fake 서버는 품목과 관계없이 고정 좌표를 준다.

```bash
ros2 launch repair_bringup pc_c.launch.py \
  toolbox_weights:=/home/rokey/Downloads/toolbox_AB_seg_best.pt \
  retail_weights:=/home/rokey/Downloads/retail_3cls_seg_best.pt \
  device:=cuda:0 depth_fallback:=off
```

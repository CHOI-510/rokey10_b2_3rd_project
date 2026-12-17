# 주행용 D455 사람·자동차 검출

기존 Isaac Sim GUI 실행에 `--environment unified --robots robot1,robot2 --nav-camera --play-on-start`를 사용한다. 기존 Fast DDS 설정, `ROS_DOMAIN_ID=138`, `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`를 유지한다. ROS 2 Jazzy, cv_bridge, vision_msgs, OpenCV 및 기존 Ultralytics·PyTorch 환경이 필요하다.

V2 운영 launch로 함께 실행하려면 [주행 인수인계](../../NAVIGATION_HANDOFF.md)의 `forward_vision:=true`를 사용한다. 수동 실행은 프로젝트 루트에서 로봇마다 별도 터미널로 시작한다. 두 번째 터미널은 `robot=robot2`를 사용한다. `python3`는 ROS 2와 Ultralytics가 함께 설치된 기존 Python을 사용한다.

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=138 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
robot=robot1
PYTHONPATH="$PWD/robotics/repair_navigation_vision:${PYTHONPATH:-}" python3 \
  -m repair_navigation_vision.nav_camera_detector --ros-args \
  -r "__ns:=/$robot" -p "robot_namespace:=$robot" \
  -p use_sim_time:=true -p camera_reliable:=false -p cpu_threads:=2 \
  -p confidence:=0.35
```

모델은 [모델 안내](models/README.md)에 따라 배치한다. 선택 경로는 `-p "model_path:=/path/to/model.pt"`로 전달한다. 기본 가중치가 없으면 노드가 오류와 경로를 출력하고 종료한다.

| 토픽 | 메시지 |
| --- | --- |
| `/robotN/nav_cam/rgb` | 기존 D455 RGB, `sensor_msgs/Image` |
| `/robotN/nav_cam/annotated` | rqt Image View용 BGR, 사람 초록색·자동차 파란색, 이름과 신뢰도 |
| `/robotN/nav_cam/detections` | `vision_msgs/Detection2DArray`, COCO person=0 및 car=2 |

출력은 표시 및 검출 메시지에 한정된다. [실측 및 학습 비교](../../experiments/nav_d455_yolo11n/README.md).

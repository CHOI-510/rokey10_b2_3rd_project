# 전방 D455 주행 영상

`--nav-camera`는 활성 로봇의 기존 전방 D455에서 RGB를 발행한다. 장면 파생 과정에서 전방 Prim이 빠진 경우 원본 카메라를 기존 장착 위치에 세션 레이어로 참조한다. 원본 USD, TF와 주행 설정은 그대로다. 토픽은 `/robotN/nav_cam/rgb`이며 메시지는 `640×480 rgb8`, 프레임 ID는 `nav_camera_optical_frame`이다. YOLO 및 카메라 기반 주행 제어는 구현하지 않았다.

## 실행 및 보기

저장소 루트의 Isaac Sim 터미널에서 실행한다.

```bash
export ROS_DOMAIN_ID=138 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_fastrtps_cpp
isaacpjt/repair_shop/run_isaac.sh --headless --environment unified \
  --robots robot1,robot2 --play-on-start --nav-camera
```

ROS Jazzy를 불러온 다른 터미널에서 같은 DDS 환경을 사용하고, 로봇별로 토픽을 선택한다.

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=138 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/fastdds_whitelist.xml"
export FASTDDS_DEFAULT_PROFILES_FILE="$FASTRTPS_DEFAULT_PROFILES_FILE"
ros2 run rqt_image_view rqt_image_view /robot1/nav_cam/rgb
# robot2는 별도 창에서 /robot2/nav_cam/rgb 선택
```

## 기존 검증

| 항목 | 결과 |
|---|---|
| 정지 토픽 수신 | **PASS**. robot1·robot2에서 각 4개 RGB 프레임을 수신했다. 양쪽 모두 헤더 시각이 증가했고 영상 해시가 서로 달랐다. |
| rqt 실제 표시 | **PASS**. [robot1 화면](robot1-rqt.png)과 [robot2 화면](robot2-rqt.png)에서 정상 방향의 서로 다른 전방 장면을 확인했다. |
| 이동 중 영상 | robot1의 약 0.34m 변위 구간에서 서로 다른 22프레임을 수신했다. 최대 프레임 간격은 1.20 sim s였다. robot2 이동은 미실행이다. |
| 주행 완료 및 성능 영향 | 전체 주행 완료는 미확인이다. robot1 MoveTo는 비활성 충돌 지도 서버에 따른 Costmap 업데이트 시간 초과가 기록된 상태에서 중단됐다. 카메라 ON/OFF 성능 비교는 미실행이다. |

검증은 Isaac Sim에서 진행했다. 정지 실행 ID는 `nav-camera-rgb.dTEUx8`, 표시·이동 실행 ID는 `nav-camera-display.o0fkph`다. 두 실행의 원본 로그와 프레임 측정값은 시험 호스트의 같은 이름의 `/tmp` 디렉터리에 있다. 위 화면은 실제 rqt 위젯 캡처이며 시험 로그와 캐시는 커밋에 포함하지 않았다.

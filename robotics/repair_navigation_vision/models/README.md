# 주행 카메라 가중치

팀이 승인한 모델 공유 경로에서 YOLO11n 체크포인트를 받아 이 폴더에 nav_yolo11n.pt로 저장한다. ROS 2 설치본의 경우 ros2 pkg prefix --share repair_navigation_vision 아래 models/에 둔다. 다른 위치는 model_path로 지정한다. 모델을 찾을 수 없으면 실행 오류가 출력된다.

검증 체크포인트는 5,530,330 bytes, SHA-256은 5e6a5da93ca59e94880834edeb41cd0a8c0e10df3cfc520df0ce4b0a75b2e648이다. 저장소는 .pt를 제외하고 모델을 드라이브로 공유한다. 체크포인트를 공유하기 전에 저장소 배포 정책과 [Ultralytics 모델 라이선스](https://www.ultralytics.com/license)를 확인한다.

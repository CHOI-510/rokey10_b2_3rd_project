# PR #34 비전 회귀 검증

Jazzy의 실제 DDS 발행자로 카메라 입력 구독과 오버레이 발행을 검증한다.
테스트 입력은 합성 2×2 이미지이며 오버레이에는 모델 대역이 받은 BGR 픽셀을
그대로 실어 보낸다. 생성한 토픽은 실행마다 분리한다. 추론 API는 동일한 모델
대역으로 클래스 선택, RGB→BGR 변환, 검출이 있을 때와 없을 때의 403×640
불리언 마스크를 검증한다. 변환기는 임시 디렉터리에서 빈 입력의 종료 코드와
출력 미생성, 그리고 한 프레임 변환 시 클래스 4의 `front_bumper` 유지를 확인한다.

## 재현

```bash
source /opt/ros/jazzy/setup.bash
git diff --check
python3 experiments/pr34_vision/check_seg13.py
```

현재 `ROS_DOMAIN_ID`와 `ROS_HOME`을 그대로 사용한다. 빌드, 설치 및 DB가
필요 없는 검사이며 테스트 데이터는 실행별 임시 디렉터리에 생성한다.
검증 환경은 Python 3.12.3, NumPy 1.26.4, OpenCV 4.6.0,
ROS Jazzy rclpy 7.1.13, sensor_msgs 5.3.8, rmw_fastrtps_cpp 8.4.5였다.
Ultralytics와 PyTorch는 DDS 및 API 회귀 환경에 설치되지 않았다.

## GPU와 Isaac 손목 카메라 재현

실제 `wrist_cam/rgb → seg13/overlay`, 체크포인트 SHA256, GPU 지연 시간,
검출 정확도는 **NOT TESTED**. 샌드박스의 `nvidia-smi`는 드라이버에 연결하지
못했고 기본 경로에 seg13 체크포인트가 없었다.

기본 가중치 경로는
`~/3rd_project_ws/data/seg13/local_root/runs/local/final_yolo26s-seg_640_e55_color/weights/best.pt`다.
학습 실행의 `env.json`에 기록된 Ultralytics와 PyTorch 버전을 우선 맞춘다.
기록이 없으면 [YOLO26이 추가된 Ultralytics 8.4.0](https://community.ultralytics.com/t/new-release-ultralytics-v8-4-0/1747)
이후 버전과 GPU 및 드라이버에 맞는 [PyTorch와 torchvision CUDA 휠](https://pytorch.org/get-started/previous-versions/)이
필요하다. Python은 Jazzy와 같은 3.12를 사용하고 실행 로그에 정확한 패키지
버전을 남긴다. 배포 측에서 제공한 신뢰할 수 있는 SHA256과 비교한다.

Isaac에서 손목 카메라 발행을 시작하고, 같은 ROS 도메인의 저장소 루트에서 의존성이
설치된 Python 환경으로 실행한다. 입력 발행자의 QoS와 토픽명을 먼저 확인한다.

```bash
source /opt/ros/jazzy/setup.bash
weights="${SEG13_WEIGHTS:-$HOME/3rd_project_ws/data/seg13/local_root/runs/local/final_yolo26s-seg_640_e55_color/weights/best.pt}"
test -f "$weights" || exit 1
sha256sum "$weights"
if [ -n "${SEG13_EXPECTED_SHA256:-}" ]; then
  printf '%s  %s\n' "$SEG13_EXPECTED_SHA256" "$weights" | sha256sum --check - || exit 1
fi
export CUDA_VISIBLE_DEVICES=0
python3 -c 'import sys, cv2, numpy, torch, torchvision, ultralytics, rclpy; print(sys.version, cv2.__version__, numpy.__version__, torch.__version__, torchvision.__version__, ultralytics.__version__, torch.version.cuda, rclpy.get_rmw_implementation_identifier()); assert torch.cuda.is_available(); print(torch.cuda.get_device_name(0))' || exit 1
ros2 topic info /wrist_cam/rgb --verbose
python3 repair_vision/synthetic/predict_seg13.py --weights "$weights" --ros-topic /wrist_cam/rgb --imgsz 640 --max 100
```

추론과 동시에 같은 환경을 source한 별도 터미널에서 실행한다.

```bash
source /opt/ros/jazzy/setup.bash
ros2 topic info /seg13/overlay --verbose
ros2 topic echo /seg13/overlay --once --no-arr
```

오버레이의 수신 여부, 원본과 동일한 헤더 및 해상도, 처리 프레임 수, 프레임별
추론 시간(ms)을 기록한다. Isaac에서 범퍼가 보이는 장면을 포함하고
`front_bumper` 검출 여부를 확인한다. 실제 카메라 검증은 별도 Run ID로 보존한다.

## #34 실행 비교

| Run ID | 조건 | 실제 결과 |
| --- | --- | --- |
| `run_20261214T014700734586Z_jeong-xps_pr34_vision_0a48021f` | 샌드박스 | 변환과 API 통과. DDS 소켓 권한 오류로 ROS 테스트 중단, 종료 코드 1. |
| `run_20261214T015001872392Z_jeong-xps_pr34_vision_e2448de3` | 동일 코드와 테스트, 호스트 DDS 소켓 허용 | 3개 테스트 통과, 종료 코드 0. Best Effort 및 Reliable 각각 오버레이 10개(바이트 일치), 잘못된 프레임 수신 5개, 직후 복구 5개. |

오버레이 수는 유효한 입력마다 헤더로 대응시켜 센다. 모델 대역을 사용했으므로
GPU 추론 시간과 실제 센서 FPS는 N/A다. 각 실행 폴더의 JSON에 UTC 실행 구간,
Git 기준, 실행 조건과 결과를 기록했다. 원본 결합 로그와 검토한 설정 및 diff는
실행 호스트의 로컬 `/tmp/pr34-vision-evidence/pr34_vision/<run_id>/` 아래
`logs/stdout-stderr.log`와 `config/`에서 확인할 수 있다. 첫 실행은 312 KiB,
두 번째 실행은 428 KiB이며 이 경로는 호스트 로컬 임시 저장소다.

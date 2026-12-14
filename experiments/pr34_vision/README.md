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

## #34 유효 폴리곤 0개 후속 검증

원본 프레임은 있으나 변환 후 유효 폴리곤이 0개인 실행이 출력 경로에
영향을 주는지 확인했다. 기준 PR HEAD는 `3f5d6ba`, 원격 main은 `f5ebecaf`였다.
변환은 임시 디렉터리에서 진행한다. 폴리곤이 없으면 `--min-area`와 `--eps`를
오류에 표시하고 코드 2로 종료한다. 정상 실행의 출력 반영 방식과 임시 공간
조건은 아래 후속 검증에 기록했다.

| Run ID | 조건 | 실제 결과 |
| --- | --- | --- |
| `run_20261214T020923830486Z_jeong-xps_pr34_zero_polygons_ce2b4a5b` | 변환기 수정 전, CPU 변환만 실행 | 변환기 종료 1, `iou_rows[0]`에서 IndexError. 남은 빈 라벨이 뒤이은 검사에 영향을 줌. |
| `run_20261214T020950874920Z_jeong-xps_pr34_zero_polygons_30c89410` | 변환기 수정 후, 전체 CPU 회귀, 호스트 DDS 소켓 허용 | 테스트 3개 통과, 종료 0. |

- 프레임 0개는 코드 2, 출력 경로 미생성.
- 면적 필터로 모든 인스턴스가 탈락하면 코드 2, 오류 메시지 확인, 출력 경로 미생성.
- 윤곽선 근사로 유효 폴리곤이 사라지면 코드 2, 오류 메시지 확인, 기존 디렉터리 목록 및 파일 바이트 일치.
- 정상 프레임은 코드 0. `data.yaml`과 라벨 모두 `front_bumper` ID 4 유지.
- Jazzy Best Effort와 Reliable 각각 오버레이 10개, 잘못된 프레임 5개 수신 및 이후 복구 5개. 추론 API와 원본 크기 마스크 검사 통과.

위의 재현 명령으로 전체 회귀를 실행한다. 변환만 확인하려면 테스트 명령 끝에
`Seg13Checks.test_dataset_conversion`을 추가한다. 16×16 합성 입력과 모델
대역을 사용했다. 실제 Isaac 카메라, 체크포인트 및 GPU 지표는 NOT TESTED.
원본 로그, 설정, diff는 실행 호스트의 로컬 임시 경로
`/tmp/pr34-zero-polygons/pr34_zero_polygons/<run_id>/` 아래
`logs/stdout-stderr.log`와 `config/`에 있다. 실행 종료 코드와 시간은 각
실행의 `metadata.json`을 참조한다.

## #34 출력 복사 실패 후속 검증

기존 출력 경로에 직접 복사하는 도중 `data.yaml`의 일부를 쓴 뒤
`OSError`를 주입하면 기존 결과가 바뀌었다. 이제 기존 출력과 새 결과를
목적지와 같은 파일시스템의 임시 디렉터리에서 합친다. 완성된 디렉터리만
Linux `renameat2(RENAME_EXCHANGE)`로 기존 경로와 교체한다. 새 경로에는
일반 디렉터리 rename을 사용한다. 교체를 지원하지 않는 파일시스템에서는
기존 출력이 보존되고 해당 실행은 오류로 종료한다. 학습 데이터 크기에 따라
변환 스테이징과 기존·새 결과를 합친 후보 디렉터리를 위한 임시 공간이 필요하다.

| Run ID | 조건 | 실제 결과 |
| --- | --- | --- |
| `run_20261214T021141618060Z_jeong-xps_pr34_publish_a1c20cef` | 직접 복사, CPU 변환 테스트, 중간 오류 주입 | 기존 `data.yaml`이 부분 내용으로 변경됨. 테스트 종료 1. |
| `run_20261214T021238746697Z_jeong-xps_pr34_publish_eafc73be` | 후보 디렉터리 복사, 중간 오류 주입 및 전체 CPU 회귀 | 기존 경로와 파일 바이트 보존, 임시 디렉터리 정리, 정상 교체 시 클래스 ID 4와 별도 결과 파일 유지. 테스트 3개 통과, 종료 0. |

기존 빈 입력, 폴리곤 0개, 패딩 지원, 잘못된 프레임 이후 복구, 모델 대역을 사용한
추론 API 회귀도 통과했다. 실제 Jazzy Best Effort 및 Reliable 각각 유효 오버레이
10개와 잘못된 프레임 이후 복구 5개를 확인했다. 위 전체 회귀 명령으로 재현한다.
Isaac 손목 카메라와 실제 가중치 추론, 카메라 FPS, GPU 추론 지연 시간은 NOT TESTED.
원본 로그와 설정은 호스트 로컬 `/tmp/pr34-publish/pr34_publish/<run_id>/`의
`logs/`와 `config/`에 있다. 실패 및 성공 실행의 로컬 크기는 각각 276 KiB와 48 KiB다.

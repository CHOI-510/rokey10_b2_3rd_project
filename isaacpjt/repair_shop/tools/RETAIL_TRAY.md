# 정비구역 이동식 트레이 파지 시험

Isaac Sim 5.1의 별도 시험 모드다. 판매대 워셔액, 엔진오일통, 전구박스 인스턴스를 이동식 트레이에 놓고 robot1을 남쪽 긴 변 앞에 세운다. 전구박스는 파지 대상에서 제외한다. 작업자 보행을 끄고 Viewport 2에 손목 D455 컬러 카메라를 띄운다.

## 실행

동일한 ROS 도메인에서 실행한다. 예시는 도메인 147이며 각 환경에 맞게 바꾼다. 외부 SEG13 에셋과 모델 파일은 로컬 설치 경로를 지정한다.

```bash
ROS_DOMAIN_ID=147 COBOT3_SEG13_ASSET=/path/to/seg13/asset \
  isaacpjt/repair_shop/run_isaac.sh --retail-tray-demo
```

별도 터미널에서 Jazzy 및 워크스페이스를 source한 뒤 소스 버전 비전 서버를 실행한다. Isaac Sim을 다시 시작하면 시뮬레이션 시각도 초기화되므로 비전 서버도 다시 시작한다.

```bash
export ROS_DOMAIN_ID=147 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/fastdds_whitelist.xml"
PYTHONPATH="$PWD/repair_vision:$PWD/repair_common:${PYTHONPATH:-}" \
  python3 -m repair_vision.detect_server --ros-args \
  -p retail_weights:=/path/to/retail_3cls_seg_v2_best.pt \
  -p toolbox_weights:=/path/to/toolbox_AB_seg_v2_best.pt -p device:=cuda:0
```

같은 ROS 환경에서 실행한다. 워셔액 실패 시 다음 지령은 중단된다. 새 장면에서 품목명을 한 개 지정하면 그 품목만 시험한다.

```bash
python3 isaacpjt/repair_shop/tools/pick_retail_bottles.py
python3 isaacpjt/repair_shop/tools/pick_retail_bottles.py engine_oil
```

`/robot1/wrist_cam/color`는 RGB8 미리보기다. 물체 좌표를 산출하는 손목 RGB-D와 TF는 같은 시뮬레이션 타임스탬프를 사용한다. 검출과 물리 적재는 별개로 판정하며 `/robot1/arm_result` 성공 응답으로 검사한다.

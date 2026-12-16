# 전방 D455 검출과 YOLO11n 추가 학습 검증

IsaacSim16 정비소 합성 RGB 1,000장(촬영 그룹 기준 train/val/test 800/100/100)을 사용했다. RTX 5080 Laptop GPU, YOLO11n, 50 epoch, 배치 8, 입력 640. COCO 80 클래스에서 사람 0과 자동차 2로 학습했다.

| 동일 보류 테스트 세트 | 학습 전 | 학습 후 |
| --- | ---: | ---: |
| mAP50 | 85.46% | 98.90% |
| mAP50–95 | 70.53% | 93.83% |
| 사람 Recall | 83.82% | 96.58% |
| 자동차 Recall | 82.11% | 100.00% |

| Isaac Sim 5.1 D455 640×480 최고 검출 신뢰도 | 원본 | 추가 학습 |
| --- | ---: | ---: |
| robot1 사람 | 84.3% | 94.2% |
| robot1 자동차 | 51.7% | 96.1% |
| robot2 사람 | 88.8% | 93.8% |
| robot2 자동차 | 43.5% | 95.3% |

Isaac Sim GUI에서 세션 전용 USD 객체를 배치하고 ROS 2 Jazzy, 도메인 138에서 두 로봇의 검출과 주석 영상 및 적용된 모델 경로를 확인했다. 최고 신뢰도는 각 실행에서 관측한 값이다. 동일 장면의 정밀도 비교와 실물 D455 검증은 미실행이다. 1.5m 추가 감속은 미구현·미검증이다.

- 원본 모델 시각 검증 Run ID repair-nav-camera-yolo.dsfAVH. 개인 모델 Run ID repair-nav-camera-private.auWHOf.
- 로컬 근거는 IsaacSim16의 /tmp/repair-nav-camera-private.auWHOf/live.json 및 report.md, 학습 비교는 사용자 로컬 학습 실행 20261216_205800_899610/comparison.json에 있다.
- 실행 명령은 [검출기 README](../../robotics/repair_navigation_vision/README.md)에 있다. PR에서는 모델 로드, 클래스 매핑, 누락 파일 오류와 정적 변경 범위를 검증했다. 학습과 Isaac 시험은 반복하지 않았다.

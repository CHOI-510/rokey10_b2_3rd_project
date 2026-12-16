# System V2 통합 체크포인트

- 기준선 확인 완료. main `d8e6d56`, Draft #112 `6010273`, 별도 기존 작업 트리 재사용. `integration/v2-navigation` 원격 ref 없음.
- #106 `a575b28`, #109 `92b699e`, #110 `3ce1ad8`는 공급 운영에 반영됨. 기존 GPU 기록과 별개로 이후 직접 접근은 물리 미검증.
- #111 `97f50e5`는 0.45 m 상판 및 상자 배치 반영. 사선 스캔·다중 적재·걸림 복구·반환은 원본 단독 구현.
- #114 `c36e2c0`는 작업자 트레이 빈자리 탐색·배치 원본 단독 구현. 정차 상태에서 수행하는 배치 경로 이관 중.
- #116 `2ad986f`의 28개 좌표는 운영 장면과 참조 일치 근거가 부족해 후보로만 보존.
- #118 `8dbd672`는 seg13 학습 및 오프라인 비교. 운영 추론과 분리 유지.
- 직전 layout Run `run_20261216T110002336931Z_jeong_layout-recheck_a1fd6359` 종료 1. 지도에만 점유된 셀 1,385개, 장면에만 점유된 셀 0개. 다른 PC의 지도 인계 전 운영 지도는 보존한다.

## 운영 연결

- #114 원본 깊이·점유·빈자리 선택 이관. Pocket 공구상자는 작업대 관측 후 빈자리로 하역한다. 정차 위치에서 도달 가능한 자리만 선택하며, 베이스 전진은 원본 독립 시험에 남겨 두었다. 위치 선택 실패 시 명목 위치로 떨어뜨리지 않는다.
- #111 단품 회수 일부 반영. 기존 작업 종료 회수 FSM에서 작업대 지정 관측 서비스 → 공통 몸통 파지/홈 적재 → 예약 Nav2 → 기존 홈 재파지 → 등록된 책상 좌표 반환 → 재고 반영/복귀로 연결. 사선 다중 스캔·일괄 적재·홈 걸림 복구와 요청형 운영 CLEANUP은 아직 원본 시험 경로에 있다.
- Standalone에 동일한 작업대 관측·집기·배치 진입점을 추가했다. GUI는 공통 CCTV 4채널을 창이 열릴 때만 구독하고 Web은 기존 송출을 사용한다.
- 기본 3대는 Common active 목록으로 결정한다. robot4는 `--robots 4`로 선택할 수 있다.
- 흡착 운영 PickPlace, MoveIt 보정, 별도 주행 브랜치 통합은 보류. 지게차는 기존 main의 #64 제외 상태다.

## GPU A 실행

기존 overlay와 GPU 환경에서 모델 파일은 절대경로로 주입한다. ROS Jazzy와 함께 사용할 Python은 3.12 환경이어야 한다.

```bash
export ISAAC_DIR=/absolute/path/to/isaacsim
export REPAIR_VISION_PYTHON=/absolute/path/to/jazzy-vision-venv/bin/python
export REPAIR_TOOLBOX_WEIGHTS=/absolute/path/to/toolbox_AB_seg_best.pt
export REPAIR_RETAIL_WEIGHTS=/absolute/path/to/retail_3cls_seg_best.pt
export SEG13_WEIGHTS=/absolute/path/to/seg13/best.pt
export ROS_DOMAIN_ID=218 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
./run.sh system --robots 1 --domain 218 --headless --tray-profile pocket --toolbox-direct-approach
```

동일 도메인의 별도 터미널에서 `./run.sh check --runtime --robots robot1 --timeout 12` 후 `./run.sh scenario toolbox_supply --item toolbox_A`를 사용한다. 회수까지 확인하려면 `--toolbox-supply-only`를 생략하고 작업 완료를 관제에서 접수한다. 기존 예약 Nav2 접근은 `--toolbox-direct-approach`를 생략한다. 여러 PC에서는 팀 DDS 설정을 사용하고 GPU A와 Control의 로컬 전용 검색 설정을 해제한 뒤 같은 도메인을 적용한다.

공통 위치·품목·트레이는 `repair_common/config`, 절차·예약·상태는 `operations/repair_control`, ROS Action·Detect는 `robotics`, 생산 USD 및 팔 실행기는 `isaacpjt`, 설비는 `facility`, GUI·Web은 `applications`, 선택 RMF 확장은 `extensions`에 있다.

## 검증 결과

| 실행 | 결과 |
|---|---|
| `v2-worker-tray` · `run_20261216T162844815231Z_jeong_v2-worker-tray_4197665b` | #114 원본 합성 깊이/빈자리 테스트 5개 PASS |
| `v2-final-build` · `run_20261216T163051527140Z_jeong_v2-final-build_2257706b` | colcon 11개 PASS, wall 22.265 s. 이후 순수 Python 변경은 overlay symlink와 구문 확인 |
| `v2-targeted` · `run_20261216T163239128764Z_jeong_v2-targeted_6c7b50a2` | 관련 단위 19개 PASS. 최초 diff 검사에서 EOF 빈 줄 발견, `e459f78` 수정 후 diff와 4대 가동 선택 통과 |
| `v2-fake-supply-return` · `run_20261216T163140023993Z_jeong_v2-fake-supply-return_9b4d5a38` | T001 Fake 공급·작업 완료·회수·충전소 복귀 SUCCESS, 105.67 s wall. part_A·driver·waste 경로 |
| 실제 조작, CUDA 모델, 다중 PC, CCTV 실시간 영상 | NOT TESTED. 이번 통합에 Isaac 실행 없음 |

원본 증거는 이 개발 PC의 `/home/eunjeong/pr112_recovery/evidence/v2-*/`에 있다. 표본과 자원 로그는 wall time 기준이다. 종전 layout 실패는 `evidence/followup/layout-recheck/`에 남아 있다. 공구상자와 #114 빈자리 물리 인수, #111 사선·다중 회수, 운영 흡착과 다른 PC 주행 브랜치 인계 확인이 남았다.

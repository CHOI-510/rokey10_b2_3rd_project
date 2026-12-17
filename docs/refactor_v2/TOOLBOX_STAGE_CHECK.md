# 공구상자 공정 실행과 남은 연결

기준은 PR #112의 a7aca61과 PR #106 원본 48dbdea다. 원본 전체 실행과 기존 운영 실행은 서로 다른 경로다. 운영 맵, USD, 에셋, 설정, 관제 코드는 이 변경에서 수정하지 않았다.

| 공정 | 원본 / 공통 호출 | Standalone 입력 및 실행 | 관제 |
| --- | --- | --- | --- |
| 1, 11, 15 수납 | 기존 ArmMotion.home / SkillExecutor | 계획의 `home` 또는 `stow`. 적재 전 파지 상태에는 사용하지 않는다. | 기존 수납 응답 |
| 2, 12 예약 이동 | 기존 예약 + Nav2 | 단독 팔 계획은 `start_at`으로 시험 시작 위치를 구성한다. 주행 증거는 운영 시나리오에서 확인한다. | 기존 예약 목표 |
| 3 정면 자세·촬영 | #106 정면 IK / `front_scan.front_scan_joints` | 아래 프레임 취득 명령. 또는 계획의 `front_scan`. | WristCamBridge가 같은 IK 호출 |
| 4 정면 인식 | #106 `scan_inference.py`, `scan_geometry.py` / `front_recognition.project_detections`, `select_approach` | 아래 인식·선택 명령. 같은 시각의 RGB-D 및 카메라 행렬이 필요하다. | 기존 Detect 유지. 원본 전체 후보 선택과 공통 호출은 미연결 |
| 5 메카넘 접근 | #106 wheel loop / `mecanum_approach.approach_frames` | 아래 접근 명령. 정면 인식의 월드 목표, 원본 시작 위치, 실제 수납 상태 및 독점 바퀴 제어가 필요하다. | 직접 바퀴 명령 경로는 미연결. 기존 예약 접근 유지 |
| 6, 7 상공 관측·인식 | #106 관측 및 PCA / `runtime.observe_top`, `precision.depth_points_world`, `refine_body` | 계획의 `precision_observe → precision_recognize`. 인식 seed와 같은 세션의 상공 프레임 필요. | ToolboxPick |
| 8, 9 정렬·파지 | #106 동작 기반 기존 #109 / `runtime.near_align`, `grasp_and_lift` | 계획의 `near_align → grasp`. 인식 결과와 실제 열린 그리퍼 및 선행 관절 상태 필요. | ToolboxPick |
| 10 홈 트레이 적재 | 기존 #109 / `tray_insert.insert` | 계획의 `tray_load`. 같은 세션에서 실제 lift 성공 및 전용 슬롯 필요. | ToolboxPick |
| 13, 14 재파지·배치 | 기존 PR #112 arm_skills / SkillExecutor | 계획의 `tray_retrieve → workbench_place`. 실제 슬롯 적재 상태와 작업대 preset 필요. | 기존 실행부. 담당자 최신 재파지·배치와의 동등성 미확인 |
| 16 상태·재고 | 기존 관제 | 관제 시나리오에서 확인. 단독 팔 계획은 DB/재고를 갖지 않는다. | 기존 관제 |

기존 계획 실행기는 여전히 일부 단계를 한 세션의 중단·재개로 호출한다. 개별 함수 경계는 생겼지만 모든 물리 단계를 별도 프로세스로 재시작할 수 있는 상태 전달은 구현되지 않았다. 메카넘 직접 접근을 운영에 연결하려면 기존 주행 안전 체계에서 Nav2와의 배타적 바퀴 제어 및 정지를 보장할 승인된 경계가 필요하다.

## PR #106 정면 취득, 인식, 접근

저장소 루트에서 실행한다. `ISAAC`는 기존 Standalone의 Isaac 설치 경로이고, `VISION`은 담당자가 모델을 실행한 환경의 Python이다.

```bash
SHOP=isaacpjt/repair_shop
CAP=/tmp/toolbox-front
VISION="${REPAIR_TOOLBOX_VISION_PYTHON:?Set the Python executable with ultralytics}"
WEIGHTS="${REPAIR_TOOLBOX_WEIGHTS:?Set the toolbox A/B segmentation weights}"
"$SHOP/toolbox_grasp/run.sh" --out "$CAP" --item toolbox_A \
  --current-scene --waypoint-scan --capture-front
"$VISION" "$SHOP/toolbox_grasp/scan_inference.py" \
  --image "$CAP/front_rgb.png" --weights "$WEIGHTS" --output "$CAP/detections"
(cd "$SHOP" && "$VISION" -m toolbox_grasp.front_recognition "$CAP" "$CAP/detections" toolbox_A) \
  >"$CAP/target.json"
read -r X Y YAW < <(python3 -c 'import json,sys; print(*json.load(open(sys.argv[1]))["approach_goal"])' "$CAP/target.json")
"$SHOP/toolbox_grasp/run.sh" --out /tmp/toolbox-approach --item toolbox_A \
  --current-scene --waypoint-scan --approach-goal "$X" "$Y" "$YAW"
```

서로 다른 Isaac 실행 사이에는 목표 좌표만 전달된다. 실제 파지 상태를 넘기려면 같은 세션에서 이어서 실행한다. 원본 시험 경로에는 세션 한정 장면 조정이 포함된다.

```bash
"$SHOP/toolbox_grasp/run.sh" --out /tmp/toolbox-full --item toolbox_A \
  --current-scene --waypoint-scan --attempt-pick \
  --vision-python "$VISION" --vision-weights "$WEIGHTS"
```

## 운영 경로와 개별 팔 계획

기존 빌드 및 모델 환경을 준비하고 아래를 별도 터미널에서 실행한다. 각 팔 계획의 형식과 실제 파지 상태 제약은 [공정 계약](SKILL_CATALOG.md)에 있다.

```bash
./run.sh system --robots 1 --domain 141 --tray-profile pocket --toolbox-supply-only
ROS_DOMAIN_ID=141 ./run.sh scenario toolbox_supply --item toolbox_A
./run.sh standalone --plan /tmp/toolbox-plan.yaml --tray-profile pocket --domain 217 --headless
```

정적 검증은 Python 파싱, 함수 참조 및 보호 파일 diff를 확인했다. Isaac, 모델 추론, 실제 물리, 완주 및 DB 기록은 NOT TESTED. 실제 측정값 N/A.

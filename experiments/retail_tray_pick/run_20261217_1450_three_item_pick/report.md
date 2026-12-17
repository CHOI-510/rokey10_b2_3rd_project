# 5 kg 세 물체 순차 홈 적재 시험

목적: 워셔액, 엔진오일, 전구박스를 각각 A, B, spare 홈으로 옮긴다. 조건: Isaac Sim 물리, 카메라 모델 retail_3cls_seg_v2_best.pt, 세 물체 5kg, 기본 마찰. PhysX 기준 파지 및 홈 경계 검사. 이전 USD 화면/물리 위치 불일치 미해결.

결과: 워셔액은 카메라로 검출, 양 패드 접촉, 물리상 0.1588 m 들렸으며 손끝 상대 변화 0.0083 m. 이후 홈 경계 검사 범위가 x 0.890~1.098 m, y 0.649~0.808 m, z -0.419~-0.355 m(홈 기준)로 홈 밖이라 integrated_slot_settle_failed. 적재 실패. 워셔액 운반 중 낙하한 정확한 시점과 접촉력은 미측정. 엔진오일은 카메라 보고 높이 base z 1.364 m가 검증 범위를 벗어나 retail_camera_pose_required로 접근 전 중단. 후속 홈 복귀 결과는 시뮬레이션 종료로 미수신. 전구박스는 NOT TESTED. 카메라/팔과 트레이 충돌은 미측정. 실제 로봇 미시험.

재현: config.diff 및 설정을 적용하고 `ROS_DOMAIN_ID=147 isaacpjt/repair_shop/run_isaac.sh --retail-tray-demo --wrist-camera`와 모델 검출 서버 실행, `python3 isaacpjt/repair_shop/tools/pick_retail_bottles.py washer_fluid engine_oil bulb_box`. 실패 후 엔진오일은 별도 단독 명령으로 재시도. 원본 console.log, isaac.log, vision.log, cycle.log, oil.log, config.diff 및 설정은 이 로컬 디렉터리에 있음. 별도 선행 시작 실패는 /tmp/retail-5kg-pick.wXPXkl8a/report.ko.md.

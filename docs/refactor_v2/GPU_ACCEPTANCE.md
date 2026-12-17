# 목요일 GPU 검증

1. ./run.sh build 및 ./run.sh check --usd. REPAIR_TOOLBOX_WEIGHTS, REPAIR_RETAIL_WEIGHTS, ISAAC_DIR 설정.
2. ./run.sh system --robots 1 --domain 141 --tray-profile pocket --toolbox-supply-only
3. ROS_DOMAIN_ID=141 ./run.sh check --runtime --robots robot1. READY 확인 후 Pause, E-Stop, 센서 만료에서 차단 확인.
4. ROS_DOMAIN_ID=141 ./run.sh scenario toolbox_supply --item toolbox_A. 정면 검출, 예약 접근, 상부 깊이 인식, 파지, 홈 안착, 접기, 작업대 배치, 복귀와 DB 완료를 기록한다.
5. 개별 단계는 ./run.sh standalone --plan FILE --tray-profile pocket --domain 217 --headless. Live 인식 시험은 --live를 붙이고 stages에 {skill: front_recognize, item: toolbox_A}, start_at에 toolbox_scan을 사용한다.

홈 안착 기준은 중심 30 mm, 높이 15 mm, 기울기 5°. 이후 슬롯 대비 변위 15 mm 또는 회전 5° 초과 시 재파지를 차단해야 한다. 실제 적재 포함 풋프린트, 접촉 및 주행은 NOT TESTED. 실패 시 기존 main과 stable을 롤백 기준으로 사용한다.

# 센서 융합 기반 자율주행 및 장애물 회피

## 주요 구현

- PhysX LiDAR 기반 장애물 인식
- LiDAR ICP Odometry
- Wheel Odometry 및 IMU 기반 EKF 센서 융합
- AMCL 전역 위치 추정
- Scan Refinement 및 Terminal Recovery
- Drive Gate 기반 안전 주행
- Collision Monitor 기반 장애물 안전 정지
- Local Escape 기반 횡이동 및 후진
- 주변 환경 재탐색 및 경로 안전성 확인
- 장애물 회피 후 기존 목적지 주행 재개
- 원거리 장애물 선제적 자연 우회
- 최신 위치 추정 지도 및 충돌 지도 적용

## 검증 결과

검증 일자: 2026-12-16
검증 환경: IsaacSim16 / robot1

| 시험 | 위치 오차 | 방향 오차 | 접촉 |
|---|---:|---:|---:|
| 원거리 장애물 자연 우회 | 4.18 cm | 0.052 deg | 0 |
| tool_rack 목적지 이동 | 1.95 cm | 0.613 deg | 0 |

두 시험 모두 Action status 4 및 1초 정차 유지 기록을 확보했다.

원거리 장애물 자연 우회 시험의 physical_pass는 true이다.
tool_rack은 목적지 도착 및 정밀 정차에 성공했으나
전체 시험 판정 physical_pass는 false이다.

돌발 장애물 시험에서는 안전 정지, Local Escape,
장애물 통과, 주변 환경 재탐색 및 원래 목적지 주행
재개를 확인했다.

장애물 접촉은 0건이며 최소 장애물 중심 거리는
약 0.837 m이다. 이는 차체 최소 안전거리와 다르다.

돌발 장애물 시험의 physical_pass는 false이며
최종 Action 취소 기록이 존재한다.

## 실행 구성

- ROS 2 Jazzy / Isaac Sim 5.1
- ROS_DOMAIN_ID=138
- rmw_fastrtps_cpp
- sensor_odom=true
- lidar_icp=true
- scan_refine=true
- terminal_recovery=true
- drive_gate=true
- isolated_local_escape=true
- use_sim_time=true
- require_sim_mode=true
- sensor_freshness_sec=0.35

실행 프로필:
tools/experiment/local_escape/final_20261216/

shop.yaml은 AMCL 위치 추정에 사용하고,
shop_collision.yaml은 충돌 지도에 사용한다.

## 실행 방법

기존 워크스페이스 빌드 및 환경 설정 완료 후
저장소 루트에서 실행한다.

Isaac Sim 터미널:

    export ROS_DOMAIN_ID=138
    isaacpjt/repair_shop/run_isaac.sh \
        --physics-lidar \
        --robots robot1 \
        --sensor-odom \
        --sensor-config isaacpjt/repair_shop/config/robot1_sensor_input_initial.yaml

ROS 2 Nav2 터미널:

    export ROS_DOMAIN_ID=138
    export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
    export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/fastdds_whitelist.xml"
    PROFILE="$PWD/tools/experiment/local_escape/final_20261216"

    ros2 launch repair_bringup pc_a.launch.py \
        robots:=robot1 \
        sensor_odom:=true \
        lidar_icp:=true \
        scan_refine:=true \
        use_sim_time:=true \
        require_sim_mode:=true \
        sensor_freshness_sec:=0.35 \
        encounter_yield:=false \
        wheel_kinematics_file:="$PWD/repair_navigation/params/robot1_wheel_kinematics_lateral_validation.yaml" \
        nav2_params_file:="$PROFILE/nav.yaml" \
        move_to_params_file:="$PROFILE/move_to.yaml"

회피 전용 Collision Monitor 터미널:

    export ROS_DOMAIN_ID=138
    export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
    export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/fastdds_whitelist.xml"

    ros2 launch "$PWD/tools/experiment/local_escape/final_20261216/monitor.launch.py"

## 주행 전제 조건 및 검증 범위

실제 스폰 위치와 AMCL 초기 위치가 일치해야 한다.
기존 launch가 충전소 좌표로 초기 위치를 변경하는 경우
AMCL 활성화 후 실제 스폰 위치로 초기화해야 한다.

전체 차체가 검증된 보호 영역 내부에 있는지 확인하고
기존 Collision Monitor와 회피 전용 Collision Monitor가
활성화된 상태에서 주행해야 한다.

Local Escape의 신규 검증 범위는 robot1 단독 주행이다.
위 실행 방법은 기존 launch와 성공 설정을 조합한 구성으로,
팀 공용 로봇팔 코드와 결합한 추가 주행 검증은 수행하지 않았다.

Ground Truth는 시뮬레이션 검증 결과 측정에만 사용한다.

## 검증 자료

- run.QRZiMc: 돌발 장애물 회피
- smooth-bypass.c3iBb8: 원거리 장애물 자연 우회
- tool-rack.qdwSEr: 목적지 이동 및 정밀 정차
- source_manifest.sha256: 소스 및 설정 무결성 정보

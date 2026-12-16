# D455 보조 감속 및 기존 이탈 연동

## 목적과 재현

Isaac Sim의 기존 통합 실행 옵션에 --nav-camera-depth를 추가해 RGB, 정렬 Depth, 카메라 보정값과 광학 TF를 사용한다. #117의 기존 people/car 검출기를 지정 가중치로 실행하고, 기존 MoveTo 프로파일의 ROS 파라미터에 vision_slowdown: true를 추가한다. 매핑은 person=0, car=2, 기본 거리는 1.5m, 속도 비율은 0.5다. 도메인 138과 기존 DDS를 유지한다. 노드별 기본 상태에서는 비활성화된다.

카메라 유효 관측이 사라지면 과거 객체의 거리나 클래스를 근거로 감속을 유지하지 않고 출력 제한을 점진적으로 해제한다. 기존 Collision Monitor의 정지 신호와 Drive Gate 이탈 권한 검사는 선행한다. 이 계층은 회피 방향이나 목표를 만들지 않는다.

## 결과

- 새 조건에 관련된 단위 검증 5건 PASS. 1.5m 거리 경계, STOP이 먼저 온 횡이동·후진, 빈 검출과 오래된 검출의 점진 복귀를 확인했다.
- 실제 DriveGate 명령 경로를 사용한 모의 입력에서 차체 기준 1.13m인 동안 STOP 0m/s, 승인된 첫 후진·횡이동 각각 0.10 → 0.05m/s. 이탈 권한 없는 명령은 발행되지 않았다. 증거는 IsaacSim16 로컬 /tmp/repair-vision-physical.JE0wAe/stop-escape-updated.json.
- 이전 코드의 실제 주행 Run repair-vision-slowdown.20T6Bx에서 센서 거리 1.130m, 명령 0.400 → 0.200m/s, 점진적 속도 복귀 및 복귀 MoveTo 정상 종료를 확인했다. 현재 제출 코드 시험과 구분한다.
- 현재 코드의 실제 사람 회피 시험은 도메인 138의 기존 센서 기반 로봇에서 Drive Gate가 IMU missing or stale을 보고해 출발 전 중단됐다. 안전 기준은 변경하지 않았다. 자동차·일반 장애물·robot2의 실제 주행, 접촉 계측, GT 대비 거리 5cm 및 1.5m 통과 시점 지연은 미검증이다.

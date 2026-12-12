# 후속 센서 복구 검증

모든 ROS 실행은 Jazzy 3.8.4, 도메인 157, LOCALHOST 및 합성 데이터를 사용했다.
OpenUSD 26.11은 저장 USD만 읽었다. GPU 물리 실행과 실제 센서 오차는 NOT TESTED다.

| Run ID 접미사 | 결과와 변경 조건 |
|---|---|
| b08423f6 | EKF 자동 rewind 이후 이전 stamp 12 s에 머무름. 설치된 Empty reset 서비스로 같은 프로세스에서 복구. |
| 63129636 | 4 namespaces, 32 twist 비교, 이상 입력 8건 차단. shutdown 중 일부 Python wait-set 오류를 기록. 데이터 검증은 통과. |
| 85740d24 | Python 테스트 52 passed. 별도 import 검사에서 Jazzy `rclpy.exceptions.RCLError` 가져오기 실패. 공개 예외 사용 경로로 수정. |
| 3255194f | 최종 CPU/ROS 회귀 PASS. 4 namespace, 이상 입력 9건과 짧은 오류 뒤 기준 리셋, Wheel Odometry rewind, EKF Empty reset 복구 확인. |

최종 Run의 `commands.sh`에 실행 명령이 있다. 비교 CSV는 콜백에서 수신한
Odometry의 header stamp를 sim seconds로 기록한다. 각 twist 기대값에는
합성 행렬을 사용했다. 로그와 설정 스냅샷은 각 run의 `logs/`, `config/`에 있다.

# 센서 입력 CPU 검증 비교

도메인 157, LOCALHOST, ROS Jazzy에서 실행했다. GPU 물리 실행은 NOT TESTED다.
기존 검증 브랜치 `233d2b6`의 `13750af3`, `9e06f330`에서 발견한
배열 결함을 이 브랜치에서 독립 재현했다.

| Run ID 접미사 | 실행 조건 및 결과 |
|---|---|
| 8d7f63e1 | 변경 중 CPU 회귀 45 passed. ROS 배열 초기화는 이 테스트 범위 밖. |
| 96d263e4 | 기존 wheel 배열은 BYTE_ARRAY로 추론되어 STRING_ARRAY 거부. sandbox의 DDS 인터페이스 조회 제한도 발생. |
| 73527c83 | OpenUSD 정적 검사 PASS. 바퀴 구성 및 collider 규격 확인. 그래프 구동 계수는 null. |
| eec2206c | 배열 타입 수정 뒤 EKF YAML의 정수/실수 혼합 배열 파싱 실패. |
| 7ec88ef4 | EKF 배열 수정 뒤 노드가 출력했으나 합성 vx 허용 범위를 충족하지 못함. 송신 측 콜백 처리와 DDS 준비 동기화를 바꿈. |
| 36b6800e | 초기 clock 없이 EKF 구독을 먼저 기다려 timeout. 재현 스크립트에 clock bootstrap 추가. |
| 09ec8bb7 | 초기 wheel 80개, EKF 75개, 최종 vx 0.2062 m/s. clock rewind에서 EKF 자동 복구 실패. |
| addc3560 | 최종 제어 소스 기준 CPU 회귀 45 passed, Python compile과 diff 검사 통과. |
| 06eeb650 | Launch 파라미터 서비스에서 두 배열 및 sim time 확인. 첫 EKF 수렴. 재기동 시 두 번째 clock 준비에 실패. |
| 7da3bf87 | EKF 재기동마다 clock bootstrap을 수행해 PASS. Wheel Odometry 샘플 수가 입력 개수를 넘었으므로 고유 namespace 및 clock으로 다시 검증. |
| 36ae4354 | 고유 namespace와 clock에서 wheel publisher 1개, Launch 파라미터 서비스 일치, 초기 EKF 수렴, 동일 wheel 노드의 rewind 복귀 및 재시작 EKF 수렴 확인. |

각 run 디렉터리의 `commands.sh`, `metadata.json`, `logs/stdout-stderr.log`로 재현 및 실패 진단이 가능하다.
측정 CSV는 ROS 메시지 수신 콜백을 기준으로 기록했다. `sim_s`는 합성
메시지 timestamp, `vx_m_s` 및 `wz_rad_s`는 출력 메시지의 twist다.
측정 누락이 있는 실패 run은 해당 값이 N/A다. USD JSON은 scene의 정적 기하이며
물리 주행 데이터는 null이다. `usd-core`는 임시 디렉터리에 설치했고 서비스
복구 시 같은 버전 26.11을 사용한다. 고정 ROS 로그는 Run의 경량 복사본이
있는 경우 해당 디렉터리에서 확인한다.

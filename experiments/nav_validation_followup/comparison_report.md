# PR #30 독립 후속 QA

Jazzy Domain 159, localhost, 검증 worktree의 독립 overlay를 사용했다. 후보 소스는 기록된 SHA의 파일만 Run 디렉터리로 추출했다. 후보 브랜치 checkout, 병합 및 원격 변경은 하지 않았다. 물리 계측, 실센서 주기, GPU 부하, 시연 합격 여부는 N/A 또는 GPU_VALIDATION_PENDING이다.

| Run ID 끝 | 결과 및 조건 |
|---|---|
| 053c6e0c, 1c5ae26b | 초기 재현에서 두 배열의 BYTE_ARRAY 추론을 확인했다. 전자는 launch_ros 검증 유틸리티 시그니처 설정 오류도 포함. 후자는 기준 WheelOdometry 생성 실패. |
| e3fddafe, f2d092de | Jazzy YAML 및 launch_ros override 변환 확인. 타입 선언으로 문자열/실수 배열 수용, 설정 누락 시 미초기화 예외. 후보 82c539b WheelOdometry 시작·gap·clock reset 통과. |
| cb27a8ae | 4대 등록, 주행 서버 2대 및 팔 서버 4대. robot3·4 OFFLINE, 지정·자동 배정 제외, T001 취소. Qt 오프스크린 표시 확인. 기록 시간에는 자식 ROS 런처 정리 지연이 포함됐다. 후속 시험 스크립트는 팔 실행 파일을 직접 시작하도록 수정했다. |
| 1f39f02f, 60e9d693 | 첫 Web 요청 배정 실패. Web과 full 시험 실행 창이 일부 겹쳤으므로 안전성 판정에 사용하지 않았다. 첫 full은 두 작업 모두 완료 후 실패 예약 자동 해제를 기대한 잘못된 단언에서 실패. |
| 76f30885 | 순차 full 재실행. 시험 복사본만 robot4 시작 60%. robot1·2→lift_1, robot3·4→lift_2 자동 배정, 동시 작업/park 4개 분리/공유 목적지 대기, 두 작업 SUCCESS. 주행 실패 후 예약 보존, 소환 복구 뒤 해제, 후속 요청 취소 확인. |
| 0d2b0063 | 순차 Web 재실행, 임시 디렉터리 및 임의 포트. robot4 온라인/35%와 충전 속도 고정, 다른 두 대 offline. robot1 작업 중 추가 자동 배정 거절, HTTP 네 대 설정, 작업 요청·status·취소, Web 프로세스 재시작/재접속 확인. 브라우저 렌더링은 미검증. |
| c04f2a0a | 실제 관제 재시작이 시험 복사본 WORKING T900을 CANCELED로 닫고 이전 성공/실패/취소를 보존. |
| 9e45394b, 86854c1e, 85667928 | 1/2/4대 EKF 준비 실패. fixture가 /clock 발행 전에 센서 구독을 기다렸다. |
| 691211e0, 5f6409cd, 26b14d35 | 초기 /clock 발행 후 출력/TF 확보. yaw rate에서 첫 단언은 같은 분산을 가진 wheel의 0 입력을 반영하지 않아 2/4대 시험 실패. |
| 82926994, 98ac90a3, e87e3340 | equal-covariance 기대치 교정. 1/2/4대 모두 namespace별 filtered odom, TF 확인. 30 Hz sim stamp, 로봇당 100 합성 표본. 4대 최종 vx 0.20/0.40/0.60/0.80 m/s, yaw rate 0.025/0.050/0.075/0.100 rad/s. |
| b0e9517e | 후보 WheelOdometry 실제 DDS, 전후진/횡이동/양방향 회전·복합, 잘못된 관절·오래된 stamp, gap 이후 및 clock reset 후 출력 확인. |
| d2555f0b | **EKF 자동 복구 실패.** 10 s대에서 1 s대로 clock을 되돌린 후 새 epoch에서 100개 wheel/IMU 입력을 제공했지만 filtered 출력이 관측되지 않았다. WheelOdometry 자체 역점프 통과와 별도다. |
| 124d574e, 329da2aa | DriveGate DDS bench. 각 단절 후 ≥0.8 wall s에 upstream 35개, 최종 영점 87/86개, 최종 비영점 0개. sensor frame/TF는 fixture. 입력 복구만으로 예전 활성 상태의 출력을 풀지 않았다. |
| 2e854936, e6e7d6e0 | GT는 센서 없이 0.25 m/s 명령 통과. ROS 센서 모드와 Isaac GT heartbeat는 명령 차단. |
| 095f294f | 실제 ROS Action이 0.35 s 시험용 client deadline 뒤 취소됐다. 호출 반환 0.384 wall s. 시스템 작업 timeout 전체 사이클과 구분한다. |
| 1245e585 | GPU 정차 로그 분석기 합성 fixture에서 yaw 한계 초과 분류 확인. |
| 1adb8b58 | 후보 MoveTo Action 첫 실행은 시험용 node별 ROS override가 적용되지 않아 gate 생성 전 차단. |
| 4544dc85 | override 교정 후 실제 MoveTo→Nav2 stub 취소, MoveTo ABORTED, 종료 확인 전 추가 goal 거절, 복구 시 예전 goal 불재개 및 새 goal 수락. IMU cut 뒤 ≥0.8 wall s에 upstream 66건, 최종 영점 126건. |
| 8ed8835e | 실제 launch_ros Node의 dict override에서 STRING_ARRAY/DOUBLE_ARRAY 전달 성공. YAML 입력 및 누락 fail-fast도 동일 fixture에서 확인. |

각 디렉터리의 metadata.json에 Run ID, 호스트, Git, 명령, 시작/종료, exit code가 있다. 원본 Run의 config, DDS/launch stdout, SQLite, 자원 CSV와 플롯은 같은 호스트의 개인 경로 ws_validation/validation_artifacts/nav_validation_followup 아래에 약 14 MiB 있다. 해당 호스트에서 로컬 사용자 권한으로 접근하며 공유 경로는 아니다. 로그에서 측정 가능한 값만 위 표와 요약에 옮겼다. 기록기 자원 표본은 1초 wall 간격이다. 실패 Run도 보존했다.

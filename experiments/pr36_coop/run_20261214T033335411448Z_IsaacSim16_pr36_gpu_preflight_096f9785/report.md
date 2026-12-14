# PR #36 bf4249d IsaacSim16 실행 전 점검

2026-12-14 03:33:35 UTC에 IsaacSim16에서 세 물리 케이스의 공통
실행 조건을 확인했다. Isaac Sim 5.1.0-rc.19 실행기와 PR #35의 전방
팔 USD 생성본을 찾았다. Isaac/Kit 및 GPU compute 프로세스는 발견되지
않았다. GPU 사용량은 단일 벽시계 표본에서 514/16303 MiB였다.
별도 PID 조회로 Xorg, GNOME Shell, ChatGPT, Notion, Chrome, VS Code를 확인했다.

검증 대상은 `bf4249d9bf7d9a331d5a7062804cc51ec9352a78`이다.
해당 커밋의 실행 환경에 `Front_Bumper.usd`, 팀 학습 가중치 `best.pt`,
Seg13 Python이 없어 준비 점검이 종료 코드 1로 중단됐다. GPU 물리
테스트는 모두 미실행이었다. 기존 CPU 13개 통과 기록을 재사용했다.

| 케이스 | 결과 |
|---|---|
| 정상 | NOT TESTED. 종료 코드, 충돌 건수, 수령대 지지 및 퇴각 N/A |
| 오프셋 | NOT TESTED. 종료 코드, 충돌 건수, 수령대 지지 및 퇴각 N/A |
| 최종 접근 실패 | NOT TESTED. 종료 코드, 실패 사유, 파지 미진입 N/A |
| 실패 후 양쪽 정지 | NOT TESTED. 실측 속도와 연속 위치 N/A |

준비 점검은 `nvidia-smi`, 프로세스 목록, Isaac 실행기 및 입력 파일의
읽기 가능 여부를 확인했다.
입력을 확보한 후 협동 데모 README의 정상·오프셋 명령과 정상 명령에
`--final-approach-seconds 0.1`을 추가한 실패 명령을 사용한다. 각 실행
직전에 세션과 GPU 점유를 확인한다. 실패 실행에서는 양쪽 바퀴에 0을
보내기 직전과 이후 0.45 시뮬레이션 초 동안 양쪽 베이스의 실측 속도
또는 연속 위치를 기록해 정지 여부를 판정한다.

원본은 IsaacSim16 로컬의
`/tmp/pr36-bf4249d/pr36_gpu_preflight/run_20261214T033335411448Z_IsaacSim16_pr36_gpu_preflight_096f9785/`
(344 KiB 디스크 사용량)에 있다. 해당 호스트에서 `logs/stdout-stderr.log`,
`resources.csv` 및 `config/`를 열 수 있다. 물리 증거가 확보될 때까지 병합을 보류한다.

게시용 [준비 점검 로그](stdout-stderr.log)에서 로컬 사용자 경로와
데스크톱 앱의 크래시 추적 식별자를 가렸다.

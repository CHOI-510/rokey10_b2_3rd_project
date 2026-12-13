# run_20261212T170154334580Z_jeong-xps_four_robot_bringup_56e4eace

## 목적과 조건

- 목적 | 별도 ROS 프로세스에서 모드 불일치 차단 확인
- 가설 | N/A
- 구성 | Jazzy Fast DDS, domain 158 localhost, CPU, Isaac 미실행
- 관련 이슈 | #30
- Git | agent/four-robot-bringup / 5555c6f4a4b4f61e006408acfe95606c448f68bb
- 환경 | jeong-xps · Linux-7.0.0-44-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
bash -c 'source /opt/ros/jazzy/setup.bash && export PYTHONPATH="$PWD/repair_navigation:$PYTHONPATH" ROS_DOMAIN_ID=158 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST && python3 "${EXPERIMENT_RUN_DIR}/config/repair-drive-dds-processes.py"'
```

- 시작 / 종료 | 2026-12-12T17:01:54.405066+00:00 / 2026-12-12T17:02:02.340049+00:00
- 명령 종료 결과 | PASS (0)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | 없음

## 해석과 재현

[실행 명령](commands.sh)과 메타데이터의 환경을 사용한다.
명령 종료 결과를 기준으로 표시했다. 검증 기준별 판정, 원인, 미측정 지표,
이전 Run과의 비교는 실행 담당자가 실제 로그와 측정에 근거해 보완한다.

![실측 그래프](figures/measurements.png)

## 적용 범위

CPU에서 ROS 메시지, mock 또는 ROS 프로세스를 사용했다. 실행 명령과 원본
출력을 각각 commands.sh와 logs/stdout-stderr.log에 보존했다. 시험별 비교는
HANDOFF_SPAWN.md의 후속 CPU 증거 표에 있다. 물리 위치, 정지 거리,
센서·TF 실제 지연 및 GPU VRAM은 N/A이며 실제 Isaac/Nav2/FSM 통합은
NOT TESTED다.

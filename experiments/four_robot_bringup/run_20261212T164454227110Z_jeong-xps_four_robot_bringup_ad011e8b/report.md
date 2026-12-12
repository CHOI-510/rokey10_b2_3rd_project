# run_20261212T164454227110Z_jeong-xps_four_robot_bringup_ad011e8b

## 목적과 조건

- 목적 | 4대 설정 및 Launch 계약 검증
- 가설 | 1·2·4대 선택과 입력 오류 거부
- 구성 | CPU, ROS Jazzy Launch 객체, domain 158 localhost, Isaac 미실행
- 관련 이슈 | #30
- Git | agent/four-robot-bringup / 9c5904950e9daf03b22b53a05ab9508c17cd0e5d
- 환경 | jeong-xps · Linux-7.0.0-44-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
python3 -m pytest -q repair_bringup/test/test_spawn_bringup.py
```

- 시작 / 종료 | 2026-12-12T16:44:54.410810+00:00 / 2026-12-12T16:44:56.256971+00:00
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

## 판정 및 한계

ROS Jazzy Launch 객체와 YAML을 사용하는 CPU 회귀다. 로봇 목록, 고유 ID 검증,
토픽 네임스페이스 인자, 센서 모듈 미제공 진단을 확인했다. 최신 실행에는 AMCL
임시 설정 및 미검증 wheel 설정 검사, 기존 주행 단위 테스트와 Python 문법 검사가
포함된다. 물리 시간, 센서 주기, 실주행 및 FSM 연동은 NOT TESTED다.
재현 명령은 commands.sh, 원래 출력은 logs/stdout-stderr.log에 있다.

# run_20261214T005416668700Z_IsaacSim01_vehicle_inout_891ebc82

## 목적과 조건

- 목적 | 차 입출고 코드 정적 회귀 검증
- 가설 | N/A
- 구성 | Ubuntu 24.04, ROS 2 Jazzy, branch feat-vehicle-inout; mock/unit tests only, no Isaac physics
- 관련 이슈 | #22
- Git | feat-vehicle-inout / f5ebecaf6837577ba3c95032d1f00b52620db7fe
- 환경 | IsaacSim01 · Linux-6.14.0-27-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
source /opt/ros/jazzy/setup.bash
```

- 시작 / 종료 | 2026-12-14T00:54:16.708371+00:00 / 2026-12-14T00:54:16.731870+00:00
- 명령 종료 결과 | FAIL (127)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | 없음

## 해석과 재현

[실행 명령](commands.sh)과 메타데이터의 환경을 사용한다.
명령 종료 결과를 기준으로 표시했다. 검증 기준별 판정, 원인, 미측정 지표,
이전 Run과의 비교는 실행 담당자가 실제 로그와 측정에 근거해 보완한다.

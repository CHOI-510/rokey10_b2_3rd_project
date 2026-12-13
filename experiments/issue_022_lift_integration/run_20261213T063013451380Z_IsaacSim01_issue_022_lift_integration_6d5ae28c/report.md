# run_20261213T063013451380Z_IsaacSim01_issue_022_lift_integration_6d5ae28c

## 목적과 조건

- 목적 | 리프트 저속 구동 회귀 테스트
- 가설 | 적재 리프트 저속 램프와 감쇠 변경이 기존 테스트 회귀를 만들지 않는다
- 구성 | CPU unit tests; physical vehicle response not tested; ROS_DOMAIN_ID=137 Isaac instance not restarted or duplicated
- 관련 이슈 | #22
- Git | fix-22-lift-car-contact / 08ae5a00fd913befec05158b29ee7f1b3d0349db
- 환경 | IsaacSim01 · Linux-6.14.0-27-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
./test.sh
```

- 시작 / 종료 | 2026-12-13T06:30:13.480807+00:00 / 2026-12-13T06:30:30.212651+00:00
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

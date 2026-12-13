# run_20261213T061717935813Z_IsaacSim01_issue_022_lift_integration_f4d744d4

## 목적과 조건

- 목적 | 리프트 초기 자세 수정 회귀 테스트
- 가설 | 초기 pose 보정 변경이 기존 ROS 및 패키지 코드 회귀를 만들지 않는다
- 구성 | CPU unit tests; GPU physics not run; ROS_DOMAIN_ID=137 Isaac process already active with pre-change code
- 관련 이슈 | #22
- Git | fix-22-lift-car-contact / 08ae5a00fd913befec05158b29ee7f1b3d0349db
- 환경 | IsaacSim01 · Linux-6.14.0-27-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
./test.sh
```

- 시작 / 종료 | 2026-12-13T06:17:17.967169+00:00 / 2026-12-13T06:17:34.668571+00:00
- 명령 종료 결과 | PASS (0)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | 없음

## 해석과 재현

`./test.sh`: 106 passed in 16.05 s. 이는 CPU 단위 테스트이며 실제 PhysX,
차량 접촉, 리프트 구동은 NOT TESTED. Isaac 프로세스가 수정 전 코드를 이미
실행 중이어서 중복 실행하지 않았다. 측정 물리값은 N/A. 수정 스냅샷과 diff는
`config/lift_setup.py`, `config/lift_setup.diff`에 있다.

![실측 그래프](figures/measurements.png)

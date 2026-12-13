# run_20261213T070714954403Z_IsaacSim01_issue_022_lift_integration_262f8574

## 목적과 조건

- 목적 | 동일 lift drive 설정 회귀
- 가설 | 두 리프트의 구동 파라미터 통일이 저장소 테스트 회귀를 유발하지 않는다
- 구성 | CPU test suite; live physics not tested
- 관련 이슈 | #22
- Git | fix-22-lift-car-contact / 08ae5a00fd913befec05158b29ee7f1b3d0349db
- 환경 | IsaacSim01 · Linux-6.14.0-27-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
./test.sh
```

- 시작 / 종료 | 2026-12-13T07:07:14.983937+00:00 / 2026-12-13T07:07:31.742591+00:00
- 명령 종료 결과 | PASS (0)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | 없음

## 해석과 재현

`./test.sh`: 106 passed. 구문 및 offline USD 값 비교도 PASS. PhysX에서 lift_2
무부하·차량 적재 승강은 NOT TESTED. 수정 스냅샷과 diff는 `config/`에 있다.

![실측 그래프](figures/measurements.png)

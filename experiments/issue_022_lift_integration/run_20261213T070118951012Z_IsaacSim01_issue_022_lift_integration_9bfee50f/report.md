# run_20261213T070118951012Z_IsaacSim01_issue_022_lift_integration_9bfee50f

## 목적과 조건

- 목적 | 낮은 시작 위치와 상단 제한 회귀 테스트
- 가설 | 리프트 위치 범위와 차량 승강 속도 변경에도 저장소 회귀가 없다
- 구성 | CPU unit tests; PhysX/GPU and ROS/GUI not tested; existing Isaac process left untouched
- 관련 이슈 | #22
- Git | fix-22-lift-car-contact / 08ae5a00fd913befec05158b29ee7f1b3d0349db
- 환경 | IsaacSim01 · Linux-6.14.0-27-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
./test.sh
```

- 시작 / 종료 | 2026-12-13T07:01:18.981600+00:00 / 2026-12-13T07:01:35.379688+00:00
- 명령 종료 결과 | PASS (0)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | 없음

## 해석과 재현

`./test.sh`에서 106 tests PASS. 구문 검사는 별도로 PASS. 이 테스트에는
PhysX, 차량 지상 접촉, 실제 천장 간섭, ROS/GUI가 포함되지 않았다.
실제 승강과 해당 항목들은 NOT TESTED. 수정 스냅샷과 diff는 `config/`에 있다.

![실측 그래프](figures/measurements.png)

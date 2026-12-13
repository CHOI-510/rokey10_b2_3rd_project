# run_20261213T061635465555Z_IsaacSim01_issue_022_lift_integration_d8abe8f3

## 목적과 조건

- 목적 | 리프트 시작 자세 수정 정적 검증
- 가설 | 저장된 상승 q만큼 캐리지와 차량 초기 pose를 함께 낮추면 Play 직후 접촉 충격 원인을 제거할 수 있다
- 구성 | ROS_DOMAIN_ID=137; Isaac Sim 5.1 인스턴스가 수정 전 코드로 이미 실행 중이라 GPU 재시험 금지; Python syntax only
- 관련 이슈 | #22
- Git | fix-22-lift-car-contact / 08ae5a00fd913befec05158b29ee7f1b3d0349db
- 환경 | IsaacSim01 · Linux-6.14.0-27-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
python3 -m py_compile isaacpjt/repair_shop/lift_setup.py
```

- 시작 / 종료 | 2026-12-13T06:16:35.492332+00:00 / 2026-12-13T06:16:35.554877+00:00
- 명령 종료 결과 | PASS (0)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | 없음

## 해석과 재현

Python 구문 검사는 PASS. GPU 물리 검증은 NOT TESTED: ROS_DOMAIN_ID=137의
Isaac 인스턴스가 수정 전 코드로 실행 중이어서 중복 실행하지 않았다. 이 Run의
물리 측정값은 N/A이며, `/tmp/run_sim.log`는 수정 전 인스턴스의 증거다.
수정 스냅샷과 diff는 `config/lift_setup.py`, `config/lift_setup.diff`에 있다.

![실측 그래프](figures/measurements.png)

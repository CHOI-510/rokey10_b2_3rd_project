# run_20261213T072352422243Z_IsaacSim01_two_robot_lift_validation_0001273d

## 목적과 조건

- 목적 | 2로봇 자동 재생 플래그 및 monitor 정적 회귀 검증
- 가설 | 검증 전용 autoplay 옵션이 기본 실행 동작과 기존 패키지 테스트를 깨뜨리지 않는다
- 구성 | ROS_DOMAIN_ID=137; no Isaac process started by this check; syntax and CPU tests only
- 관련 이슈 | #22
- Git | fix-22-lift-car-contact / 08ae5a00fd913befec05158b29ee7f1b3d0349db
- 환경 | IsaacSim01 · Linux-6.14.0-27-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
bash -c 'python3 -m py_compile isaacpjt/repair_shop/run_sim.py tools/experiment/monitor_isaac_two_robot.py && ./test.sh'
```

- 시작 / 종료 | 2026-12-13T07:23:52.460953+00:00 / 2026-12-13T07:24:09.277918+00:00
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

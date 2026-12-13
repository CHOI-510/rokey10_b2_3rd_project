# run_20261213T072423765598Z_IsaacSim01_two_robot_lift_validation_03680ee3

## 목적과 조건

- 목적 | robot1·robot2 PhysX LiDAR 및 양 리프트 5분 통합 검증
- 가설 | 복제 로봇 2대가 충돌·리프트 간섭 없이 scan/control 토픽을 내고, 두 리프트 명령이 ok로 완료되며 Play 상태가 300초 유지된다
- 구성 | ROS_DOMAIN_ID=137; Isaac Sim 5.1; --robots robot1,robot2 --physics-lidar --play-on-start; 300 s timed from both scan streams
- 관련 이슈 | #22
- Git | fix-22-lift-car-contact / 08ae5a00fd913befec05158b29ee7f1b3d0349db
- 환경 | IsaacSim01 · Linux-6.14.0-27-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
bash -lc 'source /opt/ros/jazzy/setup.bash; export ROS_DOMAIN_ID=137; isaacpjt/repair_shop/run_isaac.sh --robots robot1,robot2 --physics-lidar --play-on-start'
```

- 시작 / 종료 | 2026-12-13T07:24:23.802654+00:00 / 2026-12-13T07:32:00.025701+00:00
- 명령 종료 결과 | FAIL (130)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | 없음

## 해석과 재현

실행 로그에서 robot2가 `[-12.5, -7.7, 1.570796]`에 복제됐고 두 리프트가
배치됐다. `--play-on-start`로 실제 Play를 시작했다. 300초 topic monitor PASS와
별도 spawn/충돌체 AABB 검사 PASS가 본 Run의 성공 기준이다. 테스트 후 Ctrl+C로
정상 종료해 명령 exit code는 130이며, Isaac crash는 없었다. 원본 고정 경로 로그는
[run_sim.log](logs/run_sim.log)이다. `run_sim.py`의 재생 옵션 스냅샷/diff는
`config/`에 있다.

![실측 그래프](figures/measurements.png)

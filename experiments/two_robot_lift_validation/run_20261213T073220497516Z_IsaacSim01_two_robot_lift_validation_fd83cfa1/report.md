# run_20261213T073220497516Z_IsaacSim01_two_robot_lift_validation_fd83cfa1

## 목적과 조건

- 목적 | robot1·robot2 기본 RTX LiDAR 비교 실행
- 가설 | 기본 RTX LiDAR scene graph가 복제 2로봇 장면에서 scan 토픽을 유지하고 크래시 없이 시작한다
- 구성 | ROS_DOMAIN_ID=137; Isaac Sim 5.1; --robots robot1,robot2; default RTX LiDAR; play-on-start; diagnostic 90 s
- 관련 이슈 | #22
- Git | fix-22-lift-car-contact / 08ae5a00fd913befec05158b29ee7f1b3d0349db
- 환경 | IsaacSim01 · Linux-6.14.0-27-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
bash -lc 'source /opt/ros/jazzy/setup.bash; export ROS_DOMAIN_ID=137; isaacpjt/repair_shop/run_isaac.sh --robots robot1,robot2 --play-on-start'
```

- 시작 / 종료 | 2026-12-13T07:32:20.541053+00:00 / 2026-12-13T07:33:52.100883+00:00
- 명령 종료 결과 | FAIL (-15)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | 없음

## 해석과 재현

기본 RTX 비교는 FAIL. 시작 후 약 23.5초에 ROS graph에서 scan 토픽은 보였지만
메시지는 발행되지 않았다. 같은 시점에 `free(): corrupted unsorted chunks`와
Carb crash reporter 경고가 발생했고, 재현 중 기록만 한 뒤 crash reporter가
멈춘 앱을 SIGTERM으로 종료했다(exit -15). 이 실행에서 LiDAR/복제/주행 코드는
수정하지 않았다. 로그는 [run_sim.log](logs/run_sim.log)이며, 4,372,968 byte
덤프는 IsaacSim01 로컬 `/tmp/isaacsim_rtx_crash_20261213_17338e4b.dmp`에 있다.
원인 분석은 이 로그만으로 확정할 수 없다.

![실측 그래프](figures/measurements.png)

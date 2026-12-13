# run_20261213T063007630170Z_IsaacSim01_issue_022_lift_integration_bb97ab42

## 목적과 조건

- 목적 | USD 리프트 시작·지지 기하 검증
- 가설 | 시작 조인트 q=0, 동일 높이 네 패드, 8 mm 프록시 간격, 적재 속도만 lift_1에 적용된다
- 구성 | Offline USD stage evaluation; no Isaac app or PhysX; ROS_DOMAIN_ID=137 running app left untouched
- 관련 이슈 | #22
- Git | fix-22-lift-car-contact / 08ae5a00fd913befec05158b29ee7f1b3d0349db
- 환경 | IsaacSim01 · Linux-6.14.0-27-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
env PYTHONPATH=/home/rokey/isaacsim/extscache/omni.usd.libs-1.0.1+69cbf6ad.lx64.r.cp311:/home/rokey/3rd_project_ws/src/repair_project/isaacpjt/repair_shop LD_LIBRARY_PATH=/home/rokey/isaacsim/extscache/omni.usd.libs-1.0.1+69cbf6ad.lx64.r.cp311/bin:/home/rokey/isaacsim/kit /home/rokey/isaacsim/kit/python/bin/python3 experiments/issue_022_lift_integration/verify_spawn_pose.py
```

- 시작 / 종료 | 2026-12-13T06:30:07.661403+00:00 / 2026-12-13T06:30:08.144197+00:00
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

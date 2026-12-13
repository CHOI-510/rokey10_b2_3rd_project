# run_20261213T072912716686Z_IsaacSim01_two_robot_lift_validation_d6e55f4c

## 목적과 조건

- 목적 | 생성된 2로봇 USD의 스폰·환경·리프트 간섭 정적 검사
- 가설 | robot1/2 스폰 AABB가 서로, 환경 충돌체, 리프트 및 차량과 겹치지 않는다
- 구성 | Offline USD AABB test; generated robot clone stage; no Isaac app
- 관련 이슈 | #22
- Git | fix-22-lift-car-contact / 08ae5a00fd913befec05158b29ee7f1b3d0349db
- 환경 | IsaacSim01 · Linux-6.14.0-27-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
env PYTHONPATH=/home/rokey/isaacsim/extscache/omni.usd.libs-1.0.1+69cbf6ad.lx64.r.cp311:/home/rokey/3rd_project_ws/src/repair_project/isaacpjt/repair_shop LD_LIBRARY_PATH=/home/rokey/isaacsim/extscache/omni.usd.libs-1.0.1+69cbf6ad.lx64.r.cp311/bin:/home/rokey/isaacsim/kit /home/rokey/isaacsim/kit/python/bin/python3 tools/experiment/check_lift_robot_clearance.py
```

- 시작 / 종료 | 2026-12-13T07:29:12.743426+00:00 / 2026-12-13T07:29:14.098452+00:00
- 명령 종료 결과 | PASS (0)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | 없음

## 해석과 재현

두 로봇 AABB는 robot1 X[-15.981,-15.103] m, Y[-8.166,-6.391] m;
robot2 X[-12.981,-12.103] m, Y[-8.166,-6.391] m였다. 각 robot AABB는
환경 충돌체와 겹치지 않았고, 두 로봇·로봇/리프트·차량/lift_2 AABB 사이에도
간섭이 없었다. 이는 정적 AABB 검사이며 PhysX 접촉 검사 아님. 복제 USD는
실행 중 생성된 `environment_setting_robot1_nav_05_spawn.usda`를 사용했다.
71,826,730 byte 복제 USD는 공유 저장소에 넣지 않고 IsaacSim01 로컬
`/tmp/environment_setting_robot1_nav_05_spawn_20261213.usda`에 보관했다.

![실측 그래프](figures/measurements.png)

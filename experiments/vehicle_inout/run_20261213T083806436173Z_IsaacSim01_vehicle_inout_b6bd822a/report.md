# run_20261213T083806436173Z_IsaacSim01_vehicle_inout_b6bd822a

## 목적과 조건

- 목적 | Sonata 입출고 경로 정적 충돌 및 추종 검증
- 가설 | 실제 USD 바닥/장애물 좌표에 맞춘 연속 경로가 리프트별 정차 오차와 환경 충돌 없이 수렴한다
- 구성 | Isaac Sim 5.1 Python USD offline route geometry; ROS_DOMAIN_ID=137; GPU physics and GUI not tested because existing Isaac process is active
- 관련 이슈 | #22
- Git | feat-22-car-inout / f4eabf13e2bf7729cdac75732c4d4c961067eff4
- 환경 | IsaacSim01 · Linux-6.14.0-27-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
/bin/bash -lc 'source /opt/ros/jazzy/setup.bash && PYTHONPATH=isaacpjt/repair_shop python3 -m py_compile isaacpjt/repair_shop/equipment_link.py tools/experiment/check_vehicle_routes.py && ./test.sh && LD_LIBRARY_PATH=/home/rokey/isaacsim/extscache/omni.usd.libs-1.0.1+69cbf6ad.lx64.r.cp311/bin:/home/rokey/isaacsim/kit PYTHONPATH=/home/rokey/isaacsim/extscache/omni.usd.libs-1.0.1+69cbf6ad.lx64.r.cp311:/home/rokey/3rd_project_ws/src/repair_project /home/rokey/isaacsim/python.sh tools/experiment/check_vehicle_routes.py'
```

- 시작 / 종료 | 2026-12-13T08:38:06.466212+00:00 / 2026-12-13T08:38:24.329628+00:00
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

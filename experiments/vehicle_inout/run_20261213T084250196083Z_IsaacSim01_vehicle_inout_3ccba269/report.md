# run_20261213T084250196083Z_IsaacSim01_vehicle_inout_3ccba269

## 목적과 조건

- 목적 | Sonata 입출고 경로, 패드 접촉 설정 및 회귀 정적 검증
- 가설 | 두 lift 경로는 환경 충돌체를 피하며, 접촉 프록시 설정 변경이 Python/저장소 회귀를 일으키지 않는다
- 구성 | Isaac Sim 5.1 Python USD route geometry; ROS_DOMAIN_ID=137; GPU PhysX/GUI omitted to avoid duplicate Isaac process
- 관련 이슈 | #22
- Git | feat-22-car-inout / f4eabf13e2bf7729cdac75732c4d4c961067eff4
- 환경 | IsaacSim01 · Linux-6.14.0-27-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
/bin/bash -lc 'source /opt/ros/jazzy/setup.bash && PYTHONPATH=isaacpjt/repair_shop python3 -m py_compile isaacpjt/repair_shop/equipment_link.py tools/experiment/check_vehicle_routes.py && ./test.sh && LD_LIBRARY_PATH=/home/rokey/isaacsim/extscache/omni.usd.libs-1.0.1+69cbf6ad.lx64.r.cp311/bin:/home/rokey/isaacsim/kit PYTHONPATH=/home/rokey/isaacsim/extscache/omni.usd.libs-1.0.1+69cbf6ad.lx64.r.cp311:/home/rokey/3rd_project_ws/src/repair_project /home/rokey/isaacsim/python.sh tools/experiment/check_vehicle_routes.py'
```

- 시작 / 종료 | 2026-12-13T08:42:50.224674+00:00 / 2026-12-13T08:43:08.242131+00:00
- 명령 종료 결과 | PASS (0)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | 없음

## 해석과 재현

정적 USD 충돌체 AABB와 경로 샘플 비교에서 두 리프트 경로의 겹침은 0건이었다.
경로 추종 계산은 1/120초 간격이며 PhysX 강체 시험은 아니다.

| 경로 | 추종 시간 | 종료 XY 오차 | 종료 방향 |
|---|---:|---:|---:|
| lift_1 입고 | 44.16 s | 0.0014 m | 90.64° |
| lift_1 후진 이탈 | 10.57 s | 0.0004 m | 90.00° |
| lift_1 전진 출고 | 81.20 s | 0.0007 m | 0.71° |
| lift_2 입고 | 30.41 s | 0.0014 m | 90.64° |
| lift_2 후진 이탈 | 13.07 s | 0.0004 m | 90.00° |
| lift_2 전진 출고 | 56.85 s | 0.0010 m | -1.18° |

저장소 테스트 106개 통과. Sonata 경계 크기 5.0245 × 2.064 × 1.483 m.
GPU PhysX 접촉과 패드 하중 전달, GUI, ROS equip_result, 실차량 승강/정지,
전체 통합 장면은 **NOT TESTED**다. 이미 실행 중인 Isaac GUI를 중복 구동하지 않았다.

재현 명령은 [commands.sh](commands.sh), stdout/stderr는
[로그](logs/stdout-stderr.log), dirty 코드/설정 차이는 [메타데이터](metadata.json)에 있다.

![실측 그래프](figures/measurements.png)

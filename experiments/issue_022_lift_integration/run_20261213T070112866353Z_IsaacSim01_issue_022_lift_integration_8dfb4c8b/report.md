# run_20261213T070112866353Z_IsaacSim01_issue_022_lift_integration_8dfb4c8b

## 목적과 조건

- 목적 | 차량 출입 높이와 안전 상승 목표 USD 검증
- 가설 | lift q=-0.9438 m에 차량 타이어가 바닥에 닿고 q=0.20 m에서 지붕이 기존보다 낮게 제한된다
- 구성 | Offline USD only; no PhysX dynamics; one existing Isaac process left untouched
- 관련 이슈 | #22
- Git | fix-22-lift-car-contact / 08ae5a00fd913befec05158b29ee7f1b3d0349db
- 환경 | IsaacSim01 · Linux-6.14.0-27-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
env PYTHONPATH=/home/rokey/isaacsim/extscache/omni.usd.libs-1.0.1+69cbf6ad.lx64.r.cp311:/home/rokey/3rd_project_ws/src/repair_project/isaacpjt/repair_shop LD_LIBRARY_PATH=/home/rokey/isaacsim/extscache/omni.usd.libs-1.0.1+69cbf6ad.lx64.r.cp311/bin:/home/rokey/isaacsim/kit /home/rokey/isaacsim/kit/python/bin/python3 experiments/issue_022_lift_integration/verify_spawn_pose.py
```

- 시작 / 종료 | 2026-12-13T07:01:12.896736+00:00 / 2026-12-13T07:01:13.432034+00:00
- 명령 종료 결과 | PASS (0)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | 없음

## 해석과 재현

오프라인 USD 결과 PASS: lift_1·2 시작 q와 하한은 -0.9438 m, 상승 상한은
0.20 m. 차량 타이어 최저점은 시작 z=0.008 m이며 최고 상승에서 지붕은
z=2.635 m다. 패드 상단 편차 0 m, proxy 간격 0.008 m. lift_1 속도
0.12 m/s, 무부하 lift_2 0.18 m/s. 실시간 PhysX 접촉·천장·ROS 결과는
NOT TESTED. 재현 스크립트는 [verify_spawn_pose.py](../verify_spawn_pose.py),
수정 스냅샷과 diff는 `config/`에 있다.

![실측 그래프](figures/measurements.png)

# run_20261213T070709855100Z_IsaacSim01_issue_022_lift_integration_dab72175

## 목적과 조건

- 목적 | lift_1·2 동일 설정 검증
- 가설 | 양 리프트가 동일한 최저·최고 위치, drive 계수, 속도로 설정된다
- 구성 | Offline USD stage only; no PhysX dynamics; no Isaac restart
- 관련 이슈 | #22
- Git | fix-22-lift-car-contact / 08ae5a00fd913befec05158b29ee7f1b3d0349db
- 환경 | IsaacSim01 · Linux-6.14.0-27-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
env PYTHONPATH=/home/rokey/isaacsim/extscache/omni.usd.libs-1.0.1+69cbf6ad.lx64.r.cp311:/home/rokey/3rd_project_ws/src/repair_project/isaacpjt/repair_shop LD_LIBRARY_PATH=/home/rokey/isaacsim/extscache/omni.usd.libs-1.0.1+69cbf6ad.lx64.r.cp311/bin:/home/rokey/isaacsim/kit /home/rokey/isaacsim/kit/python/bin/python3 experiments/issue_022_lift_integration/verify_spawn_pose.py
```

- 시작 / 종료 | 2026-12-13T07:07:09.884833+00:00 / 2026-12-13T07:07:10.320437+00:00
- 명령 종료 결과 | PASS (0)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | 없음

## 해석과 재현

오프라인 USD 검사에서 lift_1·2 모두 하한 -0.9438 m, 상한 0.20 m,
속도 0.12 m/s, stiffness 3,500,000, damping 160,000을 확인했다.
lift_1 차량 지지 프록시 설정은 유지됐다. 실제 PhysX 동작은 NOT TESTED.
재현 스크립트는 [verify_spawn_pose.py](../verify_spawn_pose.py), 수정 diff는
`config/lift_motion.diff`다.

![실측 그래프](figures/measurements.png)

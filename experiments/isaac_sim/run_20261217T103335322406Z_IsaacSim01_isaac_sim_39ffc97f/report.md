# run_20261217T103335322406Z_IsaacSim01_isaac_sim_39ffc97f

## 목적과 조건

- 목적 | 차량 바닥 유도선 USD 형상 검사
- 가설 | 양쪽 정비구역 경로에 차량 폭 선이 생성되고 충돌이 없다
- 구성 | 실제 기본 USD, ROS import mock, Isaac 물리 및 렌더링 미실행
- 관련 이슈 | N/A
- Git | feat-vehicle-floor-guides / 4b41b967e5ebd308a664becc5f344fdb48059f30
- 환경 | IsaacSim01 · Linux-6.14.0-27-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
env PYTHONPATH=/home/rokey/isaacsim/extscache/omni.usd.libs-1.0.1+69cbf6ad.lx64.r.cp311 LD_LIBRARY_PATH=/home/rokey/isaacsim/extscache/omni.usd.libs-1.0.1+69cbf6ad.lx64.r.cp311/bin /home/rokey/isaacsim/python.sh tools/experiment/vehicle_floor_guides/check.py
```

- 시작 / 종료 | 2026-12-17T10:33:35.369255+00:00 / 2026-12-17T10:33:35.611210+00:00
- 명령 종료 결과 | PASS (0)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | 그래프 생성: numpy.core.multiarray failed to import

## 해석과 재현

[실행 명령](commands.sh)과 메타데이터의 환경을 사용한다.
명령 종료 결과를 기준으로 표시했다. 검증 기준별 판정, 원인, 미측정 지표,
이전 Run과의 비교는 실행 담당자가 실제 로그와 측정에 근거해 보완한다.

실제 기본 USD와 ROS import 모의 환경에서 두 경로 모두 41개 경유점, 시각 사각형 80개를 확인했다. 차량 폭 2.064 m 기준이며 충돌 API는 없다. 렌더링과 물리 주행은 NOT TESTED. 그래프 생성은 NumPy/matplotlib 바이너리 불일치로 실패했다.

원본 로그는 이 호스트의 /tmp/repair-shop-lines-worktree/experiments/isaac_sim/run_20261217T103335322406Z_IsaacSim01_isaac_sim_39ffc97f/logs 에 보관하며 다른 호스트에서 공유된다고 가정하지 않는다.

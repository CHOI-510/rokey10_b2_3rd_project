# run_20261212T142559424139Z_jeong-xps_sensor_odom_1e3f5e37

## 목적과 조건

- 목적 | P1-6 PhysX LiDAR 노이즈 CPU 유틸 검증
- 가설 | sigma 0은 기존 scan/invalid 값을 보존하며 설정 가능 Gaussian noise는 유효 거리만 바꾸고 range 밖 값은 invalid 처리한다
- 구성 | CPU synthetic scan tests; Isaac Sim NOT RUN; no measured physics data
- 관련 이슈 | #30
- Git | feat-sensor-odom / dd374b1f97e55c799800addddf0564257aa23301
- 환경 | jeong-xps · Linux-7.0.0-44-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
bash -c 'PYTHONPATH=isaacpjt/repair_shop python3 -m pytest -q isaacpjt/repair_shop/test/test_physics_lidar_noise.py'
```

- 시작 / 종료 | 2026-12-12T14:25:59.449799+00:00 / 2026-12-12T14:26:01.207891+00:00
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

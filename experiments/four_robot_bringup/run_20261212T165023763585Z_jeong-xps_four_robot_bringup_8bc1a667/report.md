# run_20261212T165023763585Z_jeong-xps_four_robot_bringup_8bc1a667

## 목적과 조건

- 목적 | 센서 담당 커밋 abf4584 API 및 단위 테스트 확인
- 가설 | N/A
- 구성 | CPU, 별도 임시 디렉터리, Isaac 미실행
- 관련 이슈 | #30
- Git | agent/four-robot-bringup / 1a9e38472adfe125bc8305ba5648cca6b59b66c5
- 환경 | jeong-xps · Linux-7.0.0-44-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
bash -c 'scratch=$(mktemp -d /tmp/repair-sensor-api.XXXXXX) && git archive abf4584 isaacpjt/repair_shop/sensor_input.py isaacpjt/repair_shop/test/test_sensor_input.py | tar -x -C "$scratch" && PYTHONPATH="$scratch/isaacpjt/repair_shop" python3 -m pytest -q "$scratch/isaacpjt/repair_shop/test/test_sensor_input.py"'
```

- 시작 / 종료 | 2026-12-12T16:50:23.825987+00:00 / 2026-12-12T16:50:25.792824+00:00
- 명령 종료 결과 | FAIL (2)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | 없음

## 해석과 재현

[실행 명령](commands.sh)과 메타데이터의 환경을 사용한다.
명령 종료 결과를 기준으로 표시했다. 검증 기준별 판정, 원인, 미측정 지표,
이전 Run과의 비교는 실행 담당자가 실제 로그와 측정에 근거해 보완한다.

![실측 그래프](figures/measurements.png)

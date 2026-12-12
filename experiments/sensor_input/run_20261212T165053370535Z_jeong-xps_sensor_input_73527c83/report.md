# run_20261212T165053370535Z_jeong-xps_sensor_input_73527c83

## 목적과 조건

- 목적 | USD 관절, roller 및 기존 제어 그래프 정적 확인
- 가설 | 장면에 관절 및 제어 행렬이 저장되어 있다
- 구성 | OpenUSD 26.11, CPU, no physics
- 관련 이슈 | N/A
- Git | agent/sensor-input / abf458428734acc007b54def85f66ef395b2ed31
- 환경 | jeong-xps · Linux-7.0.0-44-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
bash -c 'export PYTHONPATH=/tmp/repair-sensor-usd; python3 isaacpjt/repair_shop/tools/inspect_navigation_usd.py isaacpjt/repair_shop/assets/environment_setting_robot1_nav_05.usd > "$EXPERIMENT_RUN_DIR/usd_geometry.json" && cat "$EXPERIMENT_RUN_DIR/usd_geometry.json"'
```

- 시작 / 종료 | 2026-12-12T16:50:53.416526+00:00 / 2026-12-12T16:50:53.853222+00:00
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

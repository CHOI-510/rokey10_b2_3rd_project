# run_20261216T233837559949Z_dbwlghks321-MS-7D77_retail_display_grasp_v3_e3b12052

## 목적과 조건

- 목적 | 진열서랍 engine_oil 2층(index) 전체 흐름 (3층 팔꿈치 가지 제한을 품목별로 분리)
- 가설 | engine_oil 3층은 J3>0 접근 해를 허용하면 운반 시작 시 팔뚝-쥔품목 충돌 없이 작업자 트레이에 안착한다
- 구성 | v2 retail_3cls, 스캔 tilt 0°, 층별 standoff, 4층 제외, 임시 스캔 웨이포인트, 3층 elbow 제한 washer_fluid만
- 관련 이슈 | N/A
- Git | feat/retail-display-grasp / d051a11dbf7d9081f29038c1caf0a7931252483e
- 환경 | dbwlghks321-MS-7D77 · Linux-7.0.0-38-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
isaacpjt/repair_shop/retail_grasp/run.sh --out /tmp/retail_v3_oil_L2_1 --item engine_oil --level 2 --no-close-scan
```

- 시작 / 종료 | 2026-12-16T23:38:37.601245+00:00 / 2026-12-16T23:41:41.400563+00:00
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

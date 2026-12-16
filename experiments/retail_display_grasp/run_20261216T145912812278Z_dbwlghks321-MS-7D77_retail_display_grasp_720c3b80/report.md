# run_20261216T145912812278Z_dbwlghks321-MS-7D77_retail_display_grasp_720c3b80

## 목적과 조건

- 목적 | 진열서랍 engine_oil 스캔→접근→파지→로봇 트레이 spare 홈 (Isaac Sim 5.1 headless, 물리)
- 가설 | 엔진오일은 기울인 손(≈69°)으로 충돌 없이 파지해 spare 홈에 안착한다
- 구성 | standoff 0.90, v2 retail_3cls 가중치, 임시 스캔 웨이포인트 (12.3,-5.9,-pi/2)
- 관련 이슈 | N/A
- Git | feat/retail-display-grasp / d8e6d561e1732dd81bb092795f41484d3201cc11
- 환경 | dbwlghks321-MS-7D77 · Linux-7.0.0-38-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
isaacpjt/repair_shop/retail_grasp/run.sh --out /tmp/retail_rec_oil_pick --item engine_oil --no-close-scan --standoff 0.90 --no-place
```

- 시작 / 종료 | 2026-12-16T14:59:12.852563+00:00 / 2026-12-16T15:00:51.767620+00:00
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

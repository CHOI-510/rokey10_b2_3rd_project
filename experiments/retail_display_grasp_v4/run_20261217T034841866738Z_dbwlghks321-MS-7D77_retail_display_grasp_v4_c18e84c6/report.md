# run_20261217T034841866738Z_dbwlghks321-MS-7D77_retail_display_grasp_v4_c18e84c6

## 목적과 조건

- 목적 | 진열서랍 engine_oil GUI 파지·운반·작업자 트레이 안착 6회 검증 (L1_near)
- 가설 | 명시 workplace→tray 매핑과 줄 선택 도구로 engine_oil L1_near 가 충돌 없이 Tray1 에 안착한다
- 구성 | Isaac Sim 5.1 GUI, engine_oil, level 1, row near , v2 retail_3cls, --no-close-scan, 물리 PhysX, Nav2 구간 teleport
- 관련 이슈 | N/A
- Git | feat/retail-display-grasp / c335dc8f1756fc3b149d9d423b62086be12b7b99
- 환경 | dbwlghks321-MS-7D77 · Linux-7.0.0-38-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
timeout 600 isaacpjt/repair_shop/retail_grasp/run.sh --out /tmp/retail_v4_L1_near --gui --item engine_oil --level 1 --row near --no-close-scan
```

- 시작 / 종료 | 2026-12-17T03:48:41.905815+00:00 / 2026-12-17T03:51:49.110524+00:00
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

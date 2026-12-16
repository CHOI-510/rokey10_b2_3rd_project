# run_20261216T203934995515Z_dbwlghks321-MS-7D77_retail_display_grasp_v2_09f89dc4

## 목적과 조건

- 목적 | 진열서랍 washer_fluid 0층(index) 스캔→접근→파지→로봇 트레이 spare→CV 재파지→작업자 트레이 (Isaac Sim 5.1 headless, 물리, Nav2 구간은 순간이동 대역)
- 가설 | [재시험 v4 최종] washer_fluid index 0 가 충돌 0건으로 작업자 트레이에 안착한다
- 구성 | v2 retail_3cls, 스캔 tilt 0°, 층별 standoff, 4층 제외, 임시 스캔 웨이포인트
- 관련 이슈 | N/A
- Git | feat/retail-display-grasp / d8e6d561e1732dd81bb092795f41484d3201cc11
- 환경 | dbwlghks321-MS-7D77 · Linux-7.0.0-38-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
isaacpjt/repair_shop/retail_grasp/run.sh --out /tmp/retail_rec4_washer_fluid_L0 --item washer_fluid --level 0 --no-close-scan
```

- 시작 / 종료 | 2026-12-16T20:39:35.028735+00:00 / 2026-12-16T20:41:45.625158+00:00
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

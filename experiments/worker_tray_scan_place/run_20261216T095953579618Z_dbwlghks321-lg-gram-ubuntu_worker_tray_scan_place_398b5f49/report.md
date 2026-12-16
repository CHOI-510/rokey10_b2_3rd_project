# run_20261216T095953579618Z_dbwlghks321-lg-gram-ubuntu_worker_tray_scan_place_398b5f49

## 목적과 조건

- 목적 | 재실행: boxes · mixed 시나리오 빈 구역을 5 cm 여유에 맞춰 넓힌 뒤 두 조건만 (앞 실행에서 no_free_space 거절)
- 가설 | N/A
- 구성 | GPU 노트북 RTX 5080 Isaac Sim 5.1 · robot1 · 공구상자 A · 투핑거 · --skip-drift-guard · 조건당 1회 · ONLY="boxes mixed"
- 관련 이슈 | PR 미정
- Git | feat/worker-tray-scan-place / 23286fb08c75b2f4ae940068b33bc262df7f2859
- 환경 | dbwlghks321-lg-gram-ubuntu · Linux-7.0.0-44-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
ssh <GPU_HOST> 'rm -rf /tmp/rr_matrix3; cd ~/tray_scan_test/isaacpjt/repair_shop/tray_place && ONLY="boxes mixed" ./run_matrix.sh /tmp/rr_matrix3'
```

- 시작 / 종료 | 2026-12-16T09:59:53.630382+00:00 / 2026-12-16T10:02:55.792837+00:00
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

## 판정과 해석 (실행 담당자 보완)

- 코드: `23286fb` (`ONLY="boxes mixed"` 로 두 조건만). 결과: **2/2 PASS** (장애물 이동 0, 겹침 없음).
- 세 Run 을 합친 현재 코드(물품 사이 여유 5 cm) 기준 조건별 최종 상태: empty · beside · beside_shift_y · beside_yaw15 · beside_tray2 · far · retail 은 Run 349ce9a2, boxes · mixed 는 이 Run 의 결과이다.
- 한계: 조건당 1회. 한 번에 모두 같은 HEAD 로 재실행한 Run 은 없다 (시험 배치 파일만 달라진 두 조건은 위처럼 따로 재실행).

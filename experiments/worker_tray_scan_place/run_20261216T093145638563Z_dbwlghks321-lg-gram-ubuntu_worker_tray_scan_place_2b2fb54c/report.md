# run_20261216T093145638563Z_dbwlghks321-lg-gram-ubuntu_worker_tray_scan_place_2b2fb54c

## 목적과 조건

- 목적 | 작업자 트레이 스캔 후 빈 자리 배치 · 먼 자리 전진 배치 · 정차 위치 변경 일반화 (Isaac 물리 · 헤드리스 9조건)
- 가설 | N/A
- 구성 | GPU 노트북 RTX 5080 Isaac Sim 5.1 · robot1 · 공구상자 A 배치 · 투핑거 · --skip-drift-guard · 조건당 1회 · 원격 실행(ssh) · 코드는 PR HEAD 를 rsync
- 관련 이슈 | PR 미정
- Git | feat/worker-tray-scan-place / c93d88bd2f73bec290b17a601b5706c6cd8cc21b
- 환경 | dbwlghks321-lg-gram-ubuntu · Linux-7.0.0-44-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
ssh <GPU_HOST> 'rm -rf /tmp/rr_matrix; cd ~/tray_scan_test/isaacpjt/repair_shop/tray_place && ./run_matrix.sh /tmp/rr_matrix'
```

- 시작 / 종료 | 2026-12-16T09:31:45.654119+00:00 / 2026-12-16T09:45:18.383868+00:00
- 명령 종료 결과 | FAIL (1)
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

실제 성공 기준은 명령 종료 코드가 아니라 조건별 `evidence/<조건>/result.json` 의 `verdict` 이다 (Isaac `python.sh` 는 실패해도 종료코드 0).
PASS 기준: 계획 자리가 장애물과 겹치지 않고 트레이 안 · 기본 놓을 곳이 막혀 있었음(empty 제외) · 놓은 뒤 장애물 이동 ≤ 2 cm · 최종 위치가 트레이 위·겹침 없음 · 전진했다면 원위치 복귀 ≤ 5 cm.

- 코드: `c93d88b` (PR 의 첫 구현 + main #110 병합). 물품 사이 여유 3 cm.
- 결과: **8/9 PASS, `retail` FAIL** (명령 종료 1).
- `retail` FAIL 원인: 계획한 자리는 엔진오일과 4 cm 떨어져 겹침이 없었으나(`planned_overlaps=[]`), 그리퍼를 연 직후 상자가 -y 로 약 5 cm 미끄러져 최종 AABB 가 엔진오일(이동 0.0 m)과 1.6 cm 겹쳤다. 이웃 여유(3 cm) < 놓은 뒤 이탈량(최대 5 cm).
- 같은 조건 `retail` 은 이전 개발 중 실행에서는 PASS 였다 → 조건당 1회뿐이라 반복성 통계는 없다.
- 조치: 물품 사이 여유 3 → 5 cm (`4b35ef5`). 다음 Run 으로 이어진다.

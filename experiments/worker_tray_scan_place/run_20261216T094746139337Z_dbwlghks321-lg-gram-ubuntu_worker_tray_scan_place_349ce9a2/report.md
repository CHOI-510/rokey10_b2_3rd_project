# run_20261216T094746139337Z_dbwlghks321-lg-gram-ubuntu_worker_tray_scan_place_349ce9a2

## 목적과 조건

- 목적 | 재실행: 물품 사이 여유 5 cm 반영 후 9조건 (첫 실행의 retail FAIL 수정 확인)
- 가설 | N/A
- 구성 | GPU 노트북 RTX 5080 Isaac Sim 5.1 · robot1 · 공구상자 A 배치 · 투핑거 · --skip-drift-guard · 조건당 1회 · 원격 실행(ssh) · 코드는 PR HEAD 4b35ef5 를 rsync
- 관련 이슈 | PR 미정
- Git | feat/worker-tray-scan-place / 4b35ef56d520c338e97dd295f83c4550d21995e7
- 환경 | dbwlghks321-lg-gram-ubuntu · Linux-7.0.0-44-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
ssh <GPU_HOST> 'rm -rf /tmp/rr_matrix2; cd ~/tray_scan_test/isaacpjt/repair_shop/tray_place && ./run_matrix.sh /tmp/rr_matrix2'
```

- 시작 / 종료 | 2026-12-16T09:47:46.153533+00:00 / 2026-12-16T09:59:09.235955+00:00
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

- 코드: `4b35ef5` (물품 사이 여유 5 cm). 결과: **7/9 PASS, `boxes` · `mixed` FAIL** (명령 종료 1).
- `retail` 은 PASS 로 바뀌었다 (이전 Run 의 FAIL 해소).
- `boxes` · `mixed` FAIL 원인: `worker_tray_no_free_space` (계획 자리 None → 팔을 움직이지 않고 거절). 두 시나리오의 시험 배치가 3 cm 여유 기준의 좁은 빈 구역으로 만들어져 있어 5 cm 여유에서는 들어갈 곳이 없다. 충돌·이탈은 없었고 안전한 쪽(거절)으로 동작했다.
- 조치: 두 시나리오의 빈 구역을 넓힘 (`23286fb`, 시험 배치 변경이며 코드 동작은 그대로). 다음 Run 에서 두 조건만 재실행.

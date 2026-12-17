# run_20261217T063305768987Z_IsaacSim01_retail_display_grasp_v5_0b095c0b

## 목적과 조건

- 목적 | 2층 단일 선반 · 100mm 전구박스 · 평면 2mm 패드 캡 · 테이블 가까운쪽 바닥접촉 배치 GUI 검증 (engine_oil L1 far)
- 가설 | 바닥 접촉 안착 로직과 적정 고속화로 engine_oil L1 far 가 떨굼·쓰러짐·충돌 없이 Tray1 에 안착한다
- 구성 | Isaac Sim 5.1 GUI, RTX 5080, engine_oil, level 1, row far, single-shelf Shelf1, flat 2mm pad_cap, near_edge_inset_m 0.16, touch-down place, balanced fast motion, shot-camera, v2 retail_3cls, --no-close-scan, 물리 PhysX, Nav2 구간 teleport
- 관련 이슈 | N/A
- Git | feat/retail-display-grasp / b118ba068328c7ffbb9c8444135d5cf9f05d441e
- 환경 | IsaacSim01 · Linux-6.14.0-27-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
timeout 600 isaacpjt/repair_shop/retail_grasp/run.sh --out /tmp/retail_v5_gui_engine_oil_far --gui --shot-camera --item engine_oil --level 1 --row far --no-close-scan --vision-weights /home/rokey/Downloads/retail_3cls_seg_v2_best.pt
```

- 시작 / 종료 | 2026-12-17T06:33:06.105091+00:00 / 2026-12-17T06:35:46.828731+00:00
- 명령 종료 결과 | PASS (0)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | 그래프 생성: numpy.core.multiarray failed to import

## 해석과 재현

[실행 명령](commands.sh)과 메타데이터의 환경을 사용한다.
명령 종료 결과를 기준으로 표시했다. 검증 기준별 판정, 원인, 미측정 지표,
이전 Run과의 비교는 실행 담당자가 실제 로그와 측정에 근거해 보완한다.

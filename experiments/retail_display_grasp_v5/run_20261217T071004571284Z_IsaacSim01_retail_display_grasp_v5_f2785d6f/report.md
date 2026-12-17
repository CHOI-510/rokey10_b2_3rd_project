# run_20261217T071004571284Z_IsaacSim01_retail_display_grasp_v5_f2785d6f

## 목적과 조건

- 목적 | v5 GUI: bulb_box 100mm L1 far (parallel-axis 180deg, carry_drop=false, near-edge touch-down)
- 가설 | N/A
- 구성 | RTX5080 GUI --shot-camera, Shelf1 single-shelf, 100mm bulb_box, 2mm flat pad cap, parallel-axis grasp, keep-height carry
- 관련 이슈 | N/A
- Git | feat/retail-display-grasp / b118ba068328c7ffbb9c8444135d5cf9f05d441e
- 환경 | IsaacSim01 · Linux-6.14.0-27-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
timeout 600 isaacpjt/repair_shop/retail_grasp/run.sh --out /tmp/retail_v5_gui_bulb_box_far --gui --shot-camera --item bulb_box --level 1 --row far --no-close-scan --vision-weights /home/rokey/Downloads/retail_3cls_seg_v2_best.pt
```

- 시작 / 종료 | 2026-12-17T07:10:04.918930+00:00 / 2026-12-17T07:12:40.144456+00:00
- 명령 종료 결과 | PASS (0)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | 그래프 생성: numpy.core.multiarray failed to import

## 해석과 재현

[실행 명령](commands.sh)과 메타데이터의 환경을 사용한다.
명령 종료 결과를 기준으로 표시했다. 검증 기준별 판정, 원인, 미측정 지표,
이전 Run과의 비교는 실행 담당자가 실제 로그와 측정에 근거해 보완한다.

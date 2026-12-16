# YOLO26s-seg 13종 부품/공구 분할 학습 보고서 (로컬 RTX 4060 Ti)

- Run ID: `seg13_local_s_final_20261213_152047`
- 작성: 2026-12-13 · 학습 15:20:47 ~ 16:54:02 (KST, 벽시계 93.1분)
- Git: `fccb66f82fe22cb274e1090c9aa8b24578e13b31` (main), dirty — `repair_vision/synthetic/` 미추적. 실행한 스크립트 사본을 `artifacts/train_seg13_colab.py`에 보존했다.
- 관련 데이터 생성/변환 Run: `..._vision_seg13_gen_b31ffa88`, `..._vision_seg13_gen_717809c5`, `..._vision_seg13_convert_7e218d55` (외부 저장소 `~/3rd_project_ws/data/seg13/experiments/`)

## 1. 목적
Isaac Sim Replicator 합성 데이터(13종)로 인스턴스 분할 모델을 학습하고, 색이 고정된 에셋 때문에 모델이 색으로 분류를 배우는 위험을 증강으로 줄였는지 확인한다.

## 2. 조건
| 항목 | 값 |
|---|---|
| 모델 | yolo26s-seg (사전학습 가중치에서 시작) |
| 데이터 | 10,000장 · 장면 3,334개 · train 6,931 / val 1,998 / test 1,071 (70:20:10, 장면 단위 분할) |
| 학습 | 640px · 55 epoch · **batch 8** (유효 batch 64, nbs=64) · SGD lr0=0.01 · mosaic 0 · AMP · seed 0 |
| 색 의존 완화 증강 | hsv_h=0.5, hsv_s=1.0, bgr=0.5, ToGray p=0.25 (`augmentations`) |
| 환경 | RTX 4060 Ti 8GB(Isaac Sim과 GPU 공유) · torch 2.11.0+cu128 · ultralytics 8.4.236 · Python 3.12.3 |
| 선정 방식 | 사용자 지시로 s-seg 수동 선택. 하이퍼파라미터는 compare와 같은 기본값(search 결과 미사용) |

`artifacts/final_selection.json`의 `reason` 문구("compare/search 중 val 최고")는 스크립트 기본 문구이며 이번 Run에는 해당하지 않는다. 이번은 `--final-model`로 수동 지정했다.

## 3. 결과
측정 기준: 마스크 mAP50-95, best.pt(epoch 54) 기준. test는 모델 선정에 쓰지 않았다.

| 지표 | 값 |
|---|---|
| val mask mAP50-95 | 0.8912 (학습 중 최고 epoch 54: 0.8936, 마지막 epoch 55: 0.8927) |
| test mask mAP50-95 | **0.8905** |
| test mask mAP50 | 0.9698 |
| test box mAP50-95 | 0.9445 |
| test mask 평균 recall | 0.9249 |
| 추론 속도 | 3.62 ms/image (4060 Ti, 640px, batch 8) |

![학습 곡선](artifacts/learning_curves.png)

학습 곡선(`artifacts/learning_curves.png`): val mAP는 epoch 40쯤부터 0.89 근처에서 평탄하고, val seg_loss(0.25)가 train seg_loss(0.33)보다 낮다. train/val 간격이 벌어지는 과적합 징후는 보이지 않는다. (train에는 강한 색 증강이 걸려 있어 train loss가 높게 나오는 점을 감안해야 한다.)

### 클래스별 (test, 마스크)
| 클래스 | recall | mAP50-95 |
|---|---|---|
| spanner | 0.960 | 0.870 |
| socket_wrench | 0.952 | 0.814 |
| drill | 0.956 | 0.914 |
| bulb | 0.937 | 0.788 |
| front_bumper | **0.769** | 0.866 |
| rear_bumper | **0.800** | 0.877 |
| rear_left_tire | 1.000 | 0.952 |
| rear_left_rim | 0.942 | 0.882 |
| hood | 0.866 | 0.908 |
| front_left_door | 0.948 | 0.943 |
| engine_cover | 0.968 | 0.938 |
| right_engine_rail | 0.929 | 0.898 |
| radiator_core | 0.997 | 0.926 |

![클래스별 recall과 mAP](figures/per_class_bar.png)

13개 클래스가 test에 모두 있고 모두 검출된다. recall이 낮은 클래스는 front_bumper, rear_bumper, hood이다. 원인은 이 Run으로 확인하지 못했다(프레임 밖으로 잘린 대형 부품, 서로 비슷한 형상 등이 가설이며 미검증).

### 색상 강건성 (test mask mAP50-95)
| 변형 | mAP50-95 | 원본 대비 |
|---|---|---|
| 원본 | 0.8905 | — |
| 회색조 | 0.8732 | -0.0173 |
| 색조 +60° | 0.8905 | 0.0000 |
| 색조 +120° | 0.8916 | +0.0011 |

![색상 강건성](figures/color_robustness_bar.png)

색조를 돌려도 성능이 거의 그대로이고, 색을 모두 없앤 회색조에서도 하락은 0.017이다. 색만으로 분류하는 경향은 크지 않은 것으로 보인다. 회색조에서 recall이 가장 많이 내려간 클래스는 socket_wrench(0.952→0.904), spanner(0.960→0.930), drill(0.956→0.934)이다(`color_robustness_per_class.csv`).

한계: 증강 OFF 모델과 같은 기준으로 비교하지 않았다. 따라서 "증강 덕분에 강건하다"고 결론내릴 수 없고, 이 모델이 색에 많이 의존하지 않는다는 사실만 확인했다.

### 같은 이미지 overlay
![같은 이미지 overlay](artifacts/same_image_overlays.jpg)

`artifacts/same_image_overlays.jpg` — test에서 tool_wrist / part_large / mixed 그룹별 2장씩 6장에 대한 예측 마스크. 육안으로 마스크가 대상 형상에 잘 맞는다. overlay의 에셋 색(분홍 드릴, 초록 후드 등)이 원본 에셋 색과 다르게 보이는데, 생성 단계에서 색을 이미 무작위화했는지는 확인하지 않았다(아래 미검증).

### 학습 중 생성된 추가 그림 (val 기준, Ultralytics 출력)
| 마스크 PR 곡선 | 정규화 혼동행렬 |
|---|---|
| ![PR](figures/MaskPR_curve.png) | ![CM](figures/confusion_matrix_normalized.png) |

![Ultralytics 학습 결과](figures/results.png)

## 4. 이전 Colab 결과와의 관계 (직접 비교 아님)
Colab T4(15 epoch, batch 16, 색 증강 없음)에서 val mask mAP50-95는 s 0.8872, m 0.8929였다. 이번 s(55 epoch, 색 증강, batch 8)는 val 0.8912이다.
- epoch, 증강, batch가 모두 달라 모델 크기 비교로 쓸 수 없다.
- Colab 결과 파일(CSV, 체크포인트)은 Google Drive에 있고 이 PC로 가져오지 않았다. 위 수치는 당시 노트북 출력 기록이다.

## 5. 한계와 미검증
1. l-seg와 960px는 시험하지 않았다. m-seg는 이 로컬 Run에서 돌리지 않았다.
2. 하이퍼파라미터 랜덤 서치는 m-seg에서 2 trial(mosaic 끔/0.3 한 쌍)만 설계했고 `search1`은 Colab 중단으로 끝나지 않았다. 이번 s-seg는 서치 결과를 쓰지 않았다.
3. 증강 ON/OFF 비교, mosaic ON/OFF 비교를 같은 예산으로 수행하지 않았다.
4. batch 8은 Isaac Sim이 VRAM 약 4GB를 쓰는 상황에 맞춘 것이다. `compare`의 batch 16과 조건이 다르다(유효 batch는 64로 동일). batch 4/8 속도 측정은 정식 벤치마크가 아니다.
5. W&B에는 기록하지 않았다. 사용자 키가 CoreWeave 호스팅 서버용일 가능성이 있으나(미확인) 기본 API 서버에서 권한 오류가 났다. 지표는 CSV로만 남겼다.
6. 학습 프로세스는 마지막 보고서 단계에서 `/content` 경로 권한 오류와 names 파싱 오류로 exit=1 로 끝났다(학습 자체는 완료되어 `DONE.json`이 저장됨). 스크립트의 경로와 YAML 생성을 고친 뒤 `--stage report`를 다시 실행해 exit=0 으로 평가를 만들었다. 원본 로그는 모두 보존했다.
7. 변환 폴리곤 중 IoU 0.9 미만이 8개(최소 0.583)로 라벨 품질 한계가 있다.
8. 생성 데이터에서 에셋 색이 실제로 어떻게 설정됐는지(고정/무작위)는 이번에 점검하지 않았다. 색 의존의 근본 해결은 Isaac에서 재질과 색을 무작위화해 재생성하는 것이며 NOT TESTED.
9. 보고서의 원인 설명(recall이 낮은 이유)은 가설이다.
10. 시간 일정: 사용자가 말한 12시 전후 목표보다 늦은 17시에 종료했다. Colab GPU 사용량 제한(약 8시간 이상)과 이후 로컬 전환 때문이다.

## 6. 재현 명령
```bash
S=~/3rd_project_ws/data/seg13
# 환경: ~/3rd_project_ws/envs/seg13 (torch 2.11.0+cu128, ultralytics 8.4.236, albumentations 2.0.8)
~/3rd_project_ws/envs/seg13/bin/python artifacts/train_seg13_colab.py --stage final \
  --root $S/local_root --data-dir $S/ds_10k --local-runs $S/local_runs --tag local \
  --final-model yolo26s-seg --epochs 55 --imgsz 640 --batch 8 --workers 8 \
  --final-hyp hsv_h=0.5,hsv_s=1.0,bgr=0.5,gray_p=0.25 --final-suffix _color
# 평가와 보고서
~/3rd_project_ws/envs/seg13/bin/python artifacts/train_seg13_colab.py --stage report \
  --root $S/local_root --data-dir $S/ds_10k --local-runs $S/local_runs --tag local --batch 8 --workers 8
```
정확한 명령은 `artifacts/train.cmd`, `artifacts/report.cmd`에 있다.

## 7. 증거 경로
- 공유(가벼운 파일): 이 폴더 `artifacts/` — summary.csv, per_class.csv, color_robustness*.csv, results_per_epoch.csv(epoch별 지표), learning_curves.png, same_image_overlays.jpg/json, args.yaml, DONE.json, 실행 스크립트 사본.
- 외부 저장소(공유 아님, 이 PC 로컬):
  - 원본 로그: `~/3rd_project_ws/data/seg13/local_logs/` (학습 `*.log`, 종료 코드 `*.exit`, 보고서 `report.log`/`report2.log`)
  - 가중치: `~/3rd_project_ws/data/seg13/local_root/runs/local/final_yolo26s-seg_640_e55_color/weights/{best,last}.pt` (각 23MB)
  - 데이터셋: `~/3rd_project_ws/data/seg13/ds_10k` (+ `ds_10k.zip` 559MB)
  - Colab 시도 기록: `~/3rd_project_ws/data/seg13/colab_log/attempts.md`
- 커밋/푸시는 하지 않았다.

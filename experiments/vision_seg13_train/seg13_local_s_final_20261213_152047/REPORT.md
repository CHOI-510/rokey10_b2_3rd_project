# 13종 부품·공구 분할 모델(YOLO26s-seg) 학습 보고서

> 쉽게 읽는 버전입니다. 지표마다 "그래서 무슨 뜻인지"를 덧붙였고, 기록용 원문(표 중심)은 [REPORT_record.md](REPORT_record.md)에 그대로 있습니다.

- Run ID: `seg13_local_s_final_20261213_152047`
- 학습: 2026-12-13 15:20 ~ 16:54 (KST, 93분)
- Git: `fccb66f` (main), dirty — `repair_vision/synthetic/`는 아직 Git에 없는 파일이라 실행한 스크립트 사본을 `artifacts/train_seg13_colab.py`에 넣어 두었습니다.
- 관련 데이터 생성·변환 Run: `..._vision_seg13_gen_b31ffa88`, `..._vision_seg13_gen_717809c5`, `..._vision_seg13_convert_7e218d55`

## 한눈에 보기

| 질문 | 답 |
|---|---|
| 얼마나 잘 맞히나? | 처음 보는 test 사진에서 마스크 mAP50-95 **0.8905** |
| 13종 모두 찾나? | 13종 모두 찾습니다. |
| 약한 곳은? | **front_bumper와 rear_bumper** (서로 헷갈림), hood |
| 색에 의존하나? | 색조를 돌려도 그대로, 회색조에서만 0.017 하락 → **크게 의존하지 않음** |
| 과적합인가? | 징후 없음 (val loss가 train loss보다 낮음) |

## 이 모델이 하는 일과 지표 읽는 법

사진 속 부품·공구를 찾아 **윤곽(마스크)을 픽셀 단위로** 그려 주는 모델입니다. 아래 용어만 알면 표를 읽을 수 있습니다.

| 용어 | 쉬운 뜻 |
|---|---|
| **IoU** | 모델이 그린 마스크와 정답 마스크가 얼마나 겹치는지(0~1). 1이면 완전히 같습니다. |
| **mAP50** | IoU가 0.5 이상이면 맞다고 칠 때의 점수. "대충 맞는 위치를 찾았나"입니다. |
| **mAP50-95** | IoU 기준을 0.5, 0.55, …, 0.95로 점점 엄격하게 올리며 평균낸 점수. **윤곽이 얼마나 정확한가**를 봅니다. 이 보고서의 대표 지표입니다. |
| **recall** | 실제 물체 100개 중 몇 개를 제대로 찾았나. 0.77이면 약 23개를 놓치거나 잘못 분류했다는 뜻입니다. |
| **precision** | 모델이 "있다"고 한 것 중 실제로 맞은 비율. |
| val / test | val은 학습 중 점검용, test는 마지막에 한 번 쓰는 시험용입니다. **모델 선택에는 test를 쓰지 않았습니다.** |

## 1. 데이터

Isaac Sim Replicator로 만든 합성 사진 10,000장입니다. 같은 장면의 사진이 학습과 시험에 섞이지 않도록 **장면 단위**로 70:20:10으로 나눴습니다.

| 분할 | 사진 | 장면 |
|---|---:|---:|
| 학습 | 6,931 | 2,311 |
| 검증(val) | 1,998 | 666 |
| 테스트(test) | 1,071 | 357 |

13종은 spanner, socket_wrench, drill, bulb, front_bumper, rear_bumper, rear_left_tire, rear_left_rim, hood, front_left_door, engine_cover, right_engine_rail, radiator_core이고, **모든 분할에 13종이 다 들어 있습니다.**

## 2. 어떻게 학습했나

| 항목 | 값 |
|---|---|
| 모델 | yolo26s-seg (사전학습 가중치에서 시작) |
| 학습 | 640px · 55 epoch · batch 8 (유효 batch 64) · SGD lr0=0.01 · mosaic 끔 · 혼합정밀(AMP) · seed 0 |
| 환경 | RTX 4060 Ti 8GB(Isaac Sim과 GPU를 나눠 씀) · torch 2.11.0+cu128 · ultralytics 8.4.236 |
| 선정 | 사용자 지시로 s-seg를 직접 지정. 하이퍼파라미터는 Colab `compare`와 같은 기본값 |

**색을 외우지 않게 하는 증강**을 넣었습니다. 에셋 색이 고정이면(예: 빨간 드릴) 모양이 아니라 색으로 분류를 배울 수 있기 때문입니다.

| 증강 | 하는 일 |
|---|---|
| `hsv_h=0.5` | 색조를 사실상 전 범위로 돌림 |
| `hsv_s=1.0` | 채도를 0~2배로 바꿔 거의 회색인 사진도 만듦 |
| `bgr=0.5` | 절반 확률로 R·B 채널을 맞바꿈 (빨강↔파랑) |
| ToGray 25% | 25% 확률로 흑백 사진으로 학습 |

`final_selection.json`의 "compare/search 중 val 최고"라는 문구는 스크립트 기본 문구이며, 이번 Run은 `--final-model`로 수동 지정했습니다.

## 3. 결과

### 3-1. 전체 성능

| 지표 | 값 | 쉬운 해석 |
|---|---|---|
| **test mask mAP50-95** | **0.8905** | 윤곽까지 엄격하게 따져도 평균 0.89 점. 정확도가 높은 편입니다. |
| test mask mAP50 | 0.9698 | 절반만 겹쳐도 맞는 것으로 치면 97%. 물체 위치는 거의 다 정확히 찾습니다. |
| test box mAP50-95 | 0.9445 | 네모 박스는 0.94, 윤곽은 0.89. **윤곽이 박스보다 어려운 것**이 정상이고 큰 차이는 아닙니다. |
| test mask 평균 recall | 0.9249 | 물체 100개 중 약 92개를 찾아 제대로 분류합니다. |
| val mask mAP50-95 | 0.8912 | test(0.8905)와 거의 같아서 val에 맞춰 과하게 튜닝되지 않았습니다. |
| 추론 속도 | 3.62 ms/장 | 모델 계산만 잰 값입니다(카메라·ROS 전송 제외). |

val 최고는 epoch 54의 0.8936, 마지막 epoch 55는 0.8927입니다.

### 3-2. 학습 곡선

![학습 곡선](artifacts/learning_curves.png)

- **왼쪽(val mAP):** 초반 급상승 후 epoch 40쯤부터 0.89 근처에서 평탄해집니다. 더 오래 학습해도 얻을 이득은 작아 보입니다.
- **가운데·오른쪽(loss):** 둘 다 계속 줄어듭니다. loss는 "틀린 정도"라서 낮을수록 좋습니다.
- **과적합 확인:** val loss(0.25)가 train loss(0.33)보다 **낮습니다.** train에는 강한 색 증강이 걸려 더 어려운 문제를 풀고 있기 때문입니다. val 점수가 떨어지는 구간도 없어서 과적합 징후는 없습니다.

### 3-3. 클래스별 성능

![클래스별 recall과 mAP](figures/per_class_bar.png)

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

**읽는 법**
- **recall이 낮은 곳:** front_bumper(0.77), rear_bumper(0.80), hood(0.87).
- **mAP50-95가 낮은 곳:** bulb(0.79), socket_wrench(0.81). 이 둘은 recall(0.94, 0.95)은 높은데 mAP50-95만 낮습니다. **찾기는 잘 찾지만 얇고 작아서 윤곽이 조금씩 어긋난다**는 뜻입니다(작은 물체는 몇 픽셀만 어긋나도 IoU가 크게 떨어집니다. 이 해석은 지표 패턴에서 추정한 것이며 실험으로 확인하지는 않았습니다).
- **rear_left_tire**는 recall 1.0으로 가장 쉽습니다.

### 3-4. 어디서 틀리나: 혼동행렬

아래 두 그림은 학습 중 **val** 사진으로 만든 것입니다(위 클래스별 표는 test).

| 마스크 PR 곡선 | 정규화 혼동행렬 |
|---|---|
| ![PR](figures/MaskPR_curve.png) | ![CM](figures/confusion_matrix_normalized.png) |

- **혼동행렬 읽는 법:** 세로(Predicted)는 모델의 답, 가로(True)는 정답입니다. 대각선이 진할수록 맞힌 것입니다.
- **가장 큰 실수는 front_bumper ↔ rear_bumper입니다.** 정답이 front_bumper인데 rear_bumper라고 답한 비율이 0.12, 반대가 0.13입니다. 다른 클래스끼리의 혼동은 대부분 0.01~0.03입니다. 즉 **bumper의 낮은 recall은 "못 찾아서"라기보다 앞뒤를 헷갈려서**입니다. 형상이 비슷하기 때문이라는 설명은 가설이며, 사진에서 앞뒤를 구분할 단서가 보이는지는 확인하지 않았습니다.
- **"못 찾음(background로 예측)"은 거의 없습니다** (각 클래스 0.00~0.02).
- **PR 곡선:** 오른쪽 위에 붙을수록 좋습니다. 대부분의 선이 recall 0.9 근처까지 precision 1.0 근처를 유지합니다. 아래로 처지는 두 선이 **rear_bumper(mAP50 0.900)와 front_bumper(0.913)**로, 혼동행렬과 같은 결론입니다. 나머지는 0.95~0.99입니다.

### 3-5. 색에 의존하지 않나: 색상 강건성

test 사진의 색만 바꿔서(정답 라벨은 같음) 다시 평가했습니다. 색을 외웠다면 색이 바뀔 때 점수가 크게 떨어집니다.

| 변형 | mask mAP50-95 | 원본 대비 |
|---|---|---|
| 원본 | 0.8905 | — |
| 색조 +60° | 0.8905 | 0.0000 |
| 색조 +120° | 0.8916 | +0.0011 |
| 회색조 | 0.8732 | -0.0173 |

![색상 강건성](figures/color_robustness_bar.png)

- **색조를 돌려도 점수가 그대로**입니다. 빨간 드릴이 파랗게 보여도 드릴로 인식합니다.
- **색을 아예 없애면 0.017 떨어집니다.** 회색조에서는 색 단서가 사라지고 밝기·형태만 남기 때문에 약간의 하락은 자연스럽습니다. 하락이 큰 클래스는 socket_wrench(recall 0.952→0.904), spanner(0.960→0.930), drill(0.956→0.934)입니다(`artifacts/color_robustness_per_class.csv`).
- 결론: **색에 크게 의존하지 않는 것으로 보입니다.**

**주의:** 증강을 끈 모델과 같은 기준으로 비교하지는 않았습니다. 그래서 "증강 덕분에 강건하다"가 아니라 "이 모델은 색에 크게 의존하지 않는다"까지만 말할 수 있습니다.

### 3-6. 눈으로 확인: 같은 이미지 overlay

![같은 이미지 overlay](artifacts/same_image_overlays.jpg)

test에서 작업(tool_wrist)·대형 부품(part_large)·혼합(mixed) 그룹별 2장씩, 총 6장에 모델의 예측을 그렸습니다. 마스크가 대상의 형상에 잘 맞습니다. 에셋 색이 원본과 다르게 보이는데(분홍 드릴, 초록 후드), 생성 단계에서 색을 이미 무작위로 바꿨는지는 확인하지 않았습니다.

### 3-7. Ultralytics 기본 결과 그림 (val 기준)

![Ultralytics 학습 결과](figures/results.png)

## 4. 이전 Colab 결과와의 관계

Colab T4에서 15 epoch, batch 16, 색 증강 없이 돌렸을 때 val mask mAP50-95는 s 0.8872, m 0.8929였습니다. 이번 s는 val 0.8912입니다.

**직접 비교할 수 없습니다.** epoch, 증강, batch가 모두 달라서 "s가 m만큼 좋다"고 결론내릴 수 없습니다. Colab 결과 파일(CSV, 체크포인트)은 Google Drive에 있고 이 PC로 가져오지 않았습니다.

## 5. 한계와 확인하지 않은 것

**이 결과는 합성(Isaac Sim) 데이터 안에서의 성능이며, 실제 카메라 사진이나 로봇 작업 성공률을 뜻하지 않습니다.**

1. l-seg와 960px는 시험하지 않았고, m-seg는 이번 로컬 Run에서 돌리지 않았습니다.
2. 하이퍼파라미터 랜덤 서치는 m-seg에서 2 trial(mosaic 끔/0.3 한 쌍)만 설계했고, `search1`은 Colab 중단으로 끝나지 않았습니다. 이번 s-seg는 서치 결과를 쓰지 않았습니다.
3. 증강 ON/OFF, mosaic ON/OFF 비교는 같은 예산으로 수행하지 않았습니다.
4. batch 8은 Isaac Sim이 VRAM을 약 4GB 쓰는 상황에 맞춘 값이라 `compare`(batch 16)와 조건이 다릅니다. 유효 batch는 64로 같습니다.
5. W&B에는 기록하지 않았습니다. 기본 API 서버에서 권한 오류가 났고, 키가 다른 호스팅 서버용일 수 있다는 것은 가설입니다. 지표는 CSV로만 남겼습니다.
6. 학습 프로세스는 마지막 보고서 단계에서 경로(`/content`)와 YAML 오류로 exit=1로 끝났습니다. 학습은 이미 완료(`DONE.json`)였고, 코드를 고쳐 `--stage report`를 다시 실행해 exit=0으로 평가를 만들었습니다. 원본 로그는 모두 보존했습니다.
7. 변환 폴리곤 중 IoU 0.9 미만이 8개(최소 0.583)로 라벨 품질 한계가 있습니다.
8. 생성 데이터에서 에셋 색이 어떻게 설정됐는지(고정/무작위)는 점검하지 않았습니다. 색 의존의 근본 해결은 Isaac에서 재질과 색을 무작위화해 재생성하는 것이며 **NOT TESTED**입니다.
9. bumper 혼동의 원인, 작은 물체의 윤곽 어긋남은 지표에서 읽은 가설입니다.
10. 사용자가 말한 12시 전후 목표보다 늦은 17시에 끝났습니다. Colab GPU 사용량 제한(약 8시간 이상)과 이후 로컬 전환 때문입니다.

## 6. 다음에 해볼 만한 것 (제안, 미실행)

- front/rear bumper 구분: 어느 쪽 사진에서 앞뒤 단서가 안 보이는지 오분류 사진을 확인하고, 필요하면 해당 시점 사진을 더 생성
- 증강 ON/OFF를 같은 예산으로 비교
- Isaac에서 재질·색 무작위화 후 재생성

## 7. 재현 방법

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

정확한 명령은 `artifacts/train.cmd`, `artifacts/report.cmd`에 있습니다.

## 8. 증거 경로

- **공유(가벼운 파일):** 이 폴더의 `artifacts/`(summary.csv, per_class.csv, color_robustness*.csv, results_per_epoch.csv, learning_curves.png, same_image_overlays.jpg/json, args.yaml, DONE.json, 실행 스크립트 사본)와 `figures/`
- **외부 저장소(이 PC 로컬, 공유 아님):**
  - 원본 로그 `~/3rd_project_ws/data/seg13/local_logs/`
  - 가중치 `~/3rd_project_ws/data/seg13/local_root/runs/local/final_yolo26s-seg_640_e55_color/weights/{best,last}.pt` (각 23MB)
  - 데이터셋 `~/3rd_project_ws/data/seg13/ds_10k` (+ `ds_10k.zip` 559MB)
  - Colab 시도 기록 `~/3rd_project_ws/data/seg13/colab_log/attempts.md`
- 커밋·푸시는 하지 않았습니다.

# run_20261216T034612275361Z_vm_shop_layout_2f15b42f

## 목적과 조건

- 목적 | #97 · #100 장면에 좌표 · 지도 · 에셋을 맞춘 뒤 검사
- 가설 | 장면 · 에셋 목록 · 좌표 · 지도가 서로 맞고 관제 Fake 작업이 유지된다
- 구성 | ROS 2 Jazzy(RoboStack) · OpenUSD 26.11 · Fake · Isaac 없음
- 관련 이슈 | 84
- Git | feat-84-shop-layout-common / 62b997c93fbfc8ba62ff43022ff7db55a054f92a
- 환경 | vm · Linux-6.18.44-fc-v2641-x86_64-with-glibc2.39

## 실행과 관측

```bash
bash /tmp/lay/rec.sh
```

- 시작 / 종료 | 2026-12-16T03:46:12.337353+00:00 / 2026-12-16T03:48:21.070513+00:00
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

## 결과 (사람 작성)
- `check_shop.py` 전부 통과. 같은 검사를 일부러 어긋나게 해서 돌리면 실패한다: #97 좌표 · 옛 지도 · 옛 공구상자 → 5건 실패, 옛 운반 경로(x -13.4) → 2건 실패.
- 지도 생성 방법 검증: 같은 방법으로 main(c7657b8) 장면을 만들어 PhysX 로 뽑은 기존 지도와 비교 → `shop` · `shop_collision` 모두 10 cm 를 넘게 다른 칸 0개.
- 단위 시험 366 passed (ROS 있음) · 363 passed 3 skipped (ROS 없음).
- 차량 입출고 4개 경로: 충돌 0 · 기둥 0.25 m 여유 위반 0 (`check_vehicle_routes.py`).
- Fake: `./test.sh --smoke` 통과 · GUI 클릭 7/7 (`experiments/gui_size` 의 스크립트).
- `repair_bringup/test` 2건은 main 에서도 같은 이유로 실패한다 (이 환경에 nav2_amcl 없음).
- NOT TESTED: Isaac 실행 전부 (주행 정차 · AMCL · 팔 · 범퍼 운반 · 차량 · CCTV).

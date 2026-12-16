# run_20261216T030713034742Z_vm_gui_size_cfa95497

## 목적과 조건

- 목적 | 관리자 GUI 글자 · 버튼 확대 뒤 화면과 조작 회귀
- 가설 | 크기를 키워도 버튼이 잘리지 않고 관제 요청이 그대로 동작한다
- 구성 | ROS 2 Jazzy(RoboStack) · Fake · 오프스크린 1850x1010 · Isaac 없음
- 관련 이슈 | 84
- Git | feat-84-gui-size / 0f99de229251b43ce90075d345f63d605923dce3
- 환경 | vm · Linux-6.18.44-fc-v2641-x86_64-with-glibc2.39

## 실행과 관측

```bash
bash /tmp/gm/all.sh
```

- 시작 / 종료 | 2026-12-16T03:07:13.099969+00:00 / 2026-12-16T03:08:22.556362+00:00
- 명령 종료 결과 | PASS (0)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | 그래프 생성: No module named 'matplotlib'

## 해석과 재현

[실행 명령](commands.sh)과 메타데이터의 환경을 사용한다.
명령 종료 결과를 기준으로 표시했다. 검증 기준별 판정, 원인, 미측정 지표,
이전 Run과의 비교는 실행 담당자가 실제 로그와 측정에 근거해 보완한다.

## 결과 (사람 작성)
- 단위 시험 352 passed · 0 skipped (신규 9: 배율 계산 · 스타일 변환).
- Fake 관제에 붙은 실제 GUI 창(오프스크린)에서 마우스 이벤트로 버튼을 눌러 7/7 PASS: 관제 연결, 범퍼 공급, 차량 입고, 정지, 위치 확인, 재입고, 작업 요청. 누른 버튼은 모두 잘리지 않고 전부 보였다.
- 화면: [변경 전](figures/before_1920.png) · [변경 후 1920×1080](figures/after_1920.png) · [장비 탭](figures/after_1920_equip.png) · [운영 명령 탭](figures/after_1920_ops.png) · [2560×1600](figures/after_2560.png). 카메라 무지개색은 시험 영상, 상태는 가짜 데이터다.
- 스크립트는 `repro/` 에 있다. 실행 때 쓴 경로(`/tmp/gm`, `/tmp/ros.sh`, `/tmp/ws`)가 그대로 남아 있어 다른 PC 에서는 경로를 고쳐야 한다.
- NOT TESTED: 실제 모니터 · 시연 노트북 · Isaac 카메라 영상.

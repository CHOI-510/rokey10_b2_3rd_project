# run_20261215T123320611649Z_vm_gui_web_polish_c78867f2

## 목적과 조건

- 목적 | 관리자 GUI 3대 카메라 · 레이아웃 · 로그 누적, 작업자 웹 정리 회귀
- 가설 | N/A
- 구성 | ROS 없음, pytest 단위 + GUI 오프스크린(ROS 스텁) + 웹 ?demo=1 Playwright
- 관련 이슈 | #84
- Git | feat-84-ops-d / 22ec69d4b2072d21999906e1a390e93fac1c1ca3
- 환경 | vm · Linux-6.18.44-fc-v1782-x86_64-with-glibc2.39

## 실행과 관측

```bash
./test.sh
```

- 시작 / 종료 | 2026-12-15T12:33:20.663570+00:00 / 2026-12-15T12:33:58.373954+00:00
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

## GUI · 웹 개선 결과 (사람 작성)

- 목적: 관리자 GUI 카메라를 robot1~3 동시 표시(작동 중만), 로그 누적·검색, 화면 정리 / 작업자 웹 정리(데모 데이터 최신화 포함)
- 조건: ROS 없는 VM. pytest 단위 시험 + PyQt5 오프스크린 렌더(`repro/stubs.py` 가 rclpy·인터페이스를 가짜로 대체) + 웹 `?demo=1` Playwright 캡처
- 결과: `./test.sh` 299 passed · 3 skipped (기존 296 + GUI 순수 로직 3). 웹 콘솔 오류 0
- 화면(레포 정책상 screenshots/ 는 git 제외 · PR 대화에 첨부): `screenshots/gui_before.png` → `gui_after.png`, `gui_after_ops_tab.png` · `web_before.png` → `web_after.png`
- 재현: `REPAIR_CONFIG_DIR=$PWD/repair_common/config python3 experiments/gui_web_polish/<run>/repro/shot.py out.png` (PyQt5 · numpy 필요),
  웹은 `repair_web/web` 에서 `python3 -m http.server 8766` 후 `python3 repro/webshot.py out.png 1280`
- 한계(NOT TESTED): 실제 ROS 노드 · 실제 카메라 토픽 수신 · rosbridge 연결 · 화면 갱신 부하(3대 × 640×403 rgb8 5 Hz). GPU 노트북에서 `pc_b gui:=true` 로 확인 필요

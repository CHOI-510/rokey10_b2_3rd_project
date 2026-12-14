# run_20261214T171115398443Z_dbwlghks321-MS-7D77_hw_pedestal_tray_chamfer_clr8_4adb52e3

## 목적과 조건

- 목적 | 공구상자 홈 입구 10 mm 모따기 + 사방 여유 8 mm 후 안착 · j1 360° 회전 재시험 (공구함 CV 세션 요청: 넣을 때 끼임). 여유 12 mm 시도에서 B 가 15.5° 기울어 쓰러져 8 mm 로 조정
- 가설 | 상자가 홈 안에 남고 접촉 없음, 최대 기울기 < 10°
- 구성 | Isaac Sim 5.1 headless RTX, 240Hz, 홈 0.336x0.161 m 깊이 0.13 m, 모따기 10 mm x 45°, j1 20 deg/s
- 관련 이슈 | N/A
- Git | feat/pedestal-tray-toolbox / 6f8066ee275cafc49b28cd6a4526a215fe99311b
- 환경 | dbwlghks321-MS-7D77 · Linux-7.0.0-38-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
env -u PYTHONPATH -u AMENT_PREFIX_PATH -u ROS_DISTRO -u CMAKE_PREFIX_PATH /home/dbwlghks321/Documents/Codex/2026-12-12/new-chat-2/isaacsim/python.sh isaacpjt/repair_shop/tools/capture_hardware.py --out /tmp/claude-1000/-home-dbwlghks321-ws-cobot3-pjt/df00e605-8173-4597-ac50-7f18c244b147/scratchpad/rec15 --with-items --sweep-j1
```

- 시작 / 종료 | 2026-12-14T17:11:15.433959+00:00 / 2026-12-14T17:13:02.548643+00:00
- 명령 종료 결과 | PASS (0)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | [Errno 2] No such file or directory: '/tmp/claude-1000/-home-dbwlghks321-ws-cobot3-pjt/df00e605-8173-4597-ac50-7f18c244b147/scratchpad/rec15.log'

## 해석과 재현

[실행 명령](commands.sh)과 메타데이터의 환경을 사용한다.
명령 종료 결과를 기준으로 표시했다. 검증 기준별 판정, 원인, 미측정 지표,
이전 Run과의 비교는 실행 담당자가 실제 로그와 측정에 근거해 보완한다.

![실측 그래프](figures/measurements.png)

## 결과 (수동 기록 · 수치는 figures/summary_items.json 의 j1_sweep)
- 요청(공구함 CV 세션): 홈에 넣는 단계에서 끼임(사방 5 mm · 깊이 0.13 m) → 입구 모따기 또는 여유 확대
- 적용: 입구 10 mm × 45° 모따기(홈 사이 벽 0.02 m 라 한쪽 최대 10 mm) + 사방 여유 5 → 8 mm (홈 0.336 × 0.161 m, 깊이 0.13 m)
- 비교 (같은 j1 360° 회전 시험, 공구상자 B 최대 기울기): 5 mm(모따기 없음) 5.3° · **8 mm + 모따기 9.7°(홈 안에 남음)** · 12 mm + 모따기 15.5°(이웃 상자 쪽으로 쓰러짐 · 폐기, run 보존 안 함)
- 팔-물체 최단 거리 31~64 mm(접촉 없음), 최종 위치 모두 홈 안. 변위(차체 기준 최대) 공구상자 A 10.9 · B 16.0 mm / 박스 14.1 · 16.3 mm
- 끼임 해소 여부는 이 시험 범위 밖(공구함 CV 세션의 한 손가락 파지 → 삽입 시험에서 확인)
## 한계
- 12 mm 시도는 수치만 기록(run 미보존). 여유는 끼임 방지와 운반 중 흔들림 방지의 절충 · TOOLBOX_CLR 상수로 조절 후 make_pedestal_usd.py 재실행
- 홈 자세 · j1 20°/s 한 조건. AMR 반력 완화 NOT TESTED

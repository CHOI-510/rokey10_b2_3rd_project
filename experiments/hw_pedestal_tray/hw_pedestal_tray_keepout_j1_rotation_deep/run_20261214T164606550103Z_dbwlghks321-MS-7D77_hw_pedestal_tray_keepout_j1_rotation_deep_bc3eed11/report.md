# run_20261214T164606550103Z_dbwlghks321-MS-7D77_hw_pedestal_tray_keepout_j1_rotation_deep_bc3eed11

## 목적과 조건

- 목적 | 공구상자 홈 깊이 0.08 -> 0.13 m 후 j1 360° 회전 재시험 (이전 run 에서 공구상자 B 가 기울어 홈 밖으로 빠짐)
- 가설 | 공구상자가 홈 안에 남고(최종 위치 홈 안), 팔-물체 최단 거리>0, 최대 기울기 < 10°
- 구성 | Isaac Sim 5.1 headless RTX, 240Hz, 홈 자세, j1 20 deg/s, 박스 0.26x0.34x0.30 3 kg x2, 공구상자 0.8 kg x2, 공구상자 홈 깊이 0.13 m
- 관련 이슈 | N/A
- Git | feat/pedestal-tray-toolbox / 4004fef09bed004c8e2be6472e016afcbb037269
- 환경 | dbwlghks321-MS-7D77 · Linux-7.0.0-38-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
env -u PYTHONPATH -u AMENT_PREFIX_PATH -u ROS_DISTRO -u CMAKE_PREFIX_PATH /home/dbwlghks321/Documents/Codex/2026-12-12/new-chat-2/isaacsim/python.sh isaacpjt/repair_shop/tools/capture_hardware.py --out /tmp/claude-1000/-home-dbwlghks321-ws-cobot3-pjt/df00e605-8173-4597-ac50-7f18c244b147/scratchpad/rec13 --with-items --sweep-j1
```

- 시작 / 종료 | 2026-12-14T16:46:06.590571+00:00 / 2026-12-14T16:47:56.179068+00:00
- 명령 종료 결과 | PASS (0)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | [Errno 2] No such file or directory: '/tmp/claude-1000/-home-dbwlghks321-ws-cobot3-pjt/df00e605-8173-4597-ac50-7f18c244b147/scratchpad/rec13.log'

## 해석과 재현

[실행 명령](commands.sh)과 메타데이터의 환경을 사용한다.
명령 종료 결과를 기준으로 표시했다. 검증 기준별 판정, 원인, 미측정 지표,
이전 Run과의 비교는 실행 담당자가 실제 로그와 측정에 근거해 보완한다.

![실측 그래프](figures/measurements.png)

## 결과 (수동 기록 · 수치는 figures/summary_items.json 의 j1_sweep)
- 이전 run(hw_pedestal_tray_keepout_j1_rotation_shallow_FAILED_B_tipped, 홈 깊이 0.08 m): 회전 후 공구상자 B 가 기울어 홈 밖으로 빠져나옴 (사진: 해당 run figures/robot1_*_items.png). 당시 보고서의 "위로 떴다"는 상자 원점 높이만 본 축소 표현이었음 — 정정
- 깊이 0.13 m: 공구상자 A/B · 박스 2개 모두 최종 위치 홈 안. 팔-물체 최단 거리 31~82 mm(접촉 없음)
- 최대 기울기: 공구상자 B 5.3°(회전 중 일시적), A 0.2° / 박스 0~1.2°. 변위(차체 기준 최대): A 6.5 · B 10.0 mm / 박스 14.1 · 16.3 mm. AMR 밀림 최대 26~30 mm
- 가설(최종 홈 안 · 접촉 없음 · 기울기 < 10°) 충족. 단 변위 5 mm 이내 목표는 박스(14~16 mm)·공구상자 B(10 mm)에서 불충족
## 한계
- 홈 자세 · j1 20°/s 한 조건. 집기 동작 중 자세, AMR 반력 완화 NOT TESTED

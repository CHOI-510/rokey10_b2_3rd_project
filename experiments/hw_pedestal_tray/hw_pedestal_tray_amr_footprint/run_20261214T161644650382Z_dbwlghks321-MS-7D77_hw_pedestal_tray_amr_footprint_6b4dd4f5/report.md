# run_20261214T161644650382Z_dbwlghks321-MS-7D77_hw_pedestal_tray_amr_footprint_6b4dd4f5

## 목적과 조건

- 목적 | 페데스탈 평면 크기를 AMR 차체 윤곽 이내로 축소 후 안착 확인
- 가설 | 블록 ≤ AMR 윤곽(0.912x0.784), 홈 안착 낙하 1cm · 수평이동 <5mm
- 구성 | Isaac Sim 5.1 headless RTX, 240Hz, pedestal USD 참조
- 관련 이슈 | N/A
- Git | feat/pedestal-tray-toolbox / a6fa7bea0716090c13991871fa1ea40df81324ca
- 환경 | dbwlghks321-MS-7D77 · Linux-7.0.0-38-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
env -u PYTHONPATH -u AMENT_PREFIX_PATH -u ROS_DISTRO -u CMAKE_PREFIX_PATH /home/dbwlghks321/Documents/Codex/2026-12-12/new-chat-2/isaacsim/python.sh isaacpjt/repair_shop/tools/capture_hardware.py --out /tmp/claude-1000/-home-dbwlghks321-ws-cobot3-pjt/df00e605-8173-4597-ac50-7f18c244b147/scratchpad/rec4 --with-items
```

- 시작 / 종료 | 2026-12-14T16:16:44.684304+00:00 / 2026-12-14T16:17:11.834879+00:00
- 명령 종료 결과 | PASS (0)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | [Errno 21] Is a directory: '/tmp/claude-1000/-home-dbwlghks321-ws-cobot3-pjt/df00e605-8173-4597-ac50-7f18c244b147/scratchpad/rec4'

## 해석과 재현

[실행 명령](commands.sh)과 메타데이터의 환경을 사용한다.
명령 종료 결과를 기준으로 표시했다. 검증 기준별 판정, 원인, 미측정 지표,
이전 Run과의 비교는 실행 담당자가 실제 로그와 측정에 근거해 보완한다.

![실측 그래프](figures/measurements.png)

## 결과 (수동 기록)
- AMR 윤곽(robot 로컬, chassis_link 기준 · 덮개 포함 측정): x ±0.456 · y ±0.392 m = 0.912 × 0.784 m (top_link 판 0.932 × 0.790, 옆 덮개 y ±0.397)
- 페데스탈 평면: 0.932 × 0.790 → **0.912 × 0.783 m** (chassis_link 윤곽 안쪽). 높이 0.247 m 동일
- 물리 2.0 s 후 공구상자 A/B 낙하 0.010 · 수평 1.1~1.3 mm / 박스 2개 낙하 0.010 · 수평 0.6~0.7 mm
## 한계
- 윤곽은 직육면체 bbox 기준. 차체 아래쪽 모서리는 둥글고 바퀴 쪽은 안으로 들어가 있어, 사선에서는 블록이 더 커 보일 수 있음 (평면 bbox 초과는 없음)

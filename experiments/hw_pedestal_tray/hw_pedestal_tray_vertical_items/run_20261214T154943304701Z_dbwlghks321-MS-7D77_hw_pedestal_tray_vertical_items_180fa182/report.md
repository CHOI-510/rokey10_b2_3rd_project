# run_20261214T154943304701Z_dbwlghks321-MS-7D77_hw_pedestal_tray_vertical_items_180fa182

## 목적과 조건

- 목적 | 공구상자 홈을 세로(||) 배치로 변경 후 안착 확인
- 가설 | 상자 긴 변이 x(팔 방향)인 홈에 A/B 가 관통 없이 안착(낙하 1cm, 수평이동 <5mm)
- 구성 | Isaac Sim 5.1 headless RTX, 240Hz, pedestal USD 참조
- 관련 이슈 | N/A
- Git | feat/pedestal-tray-toolbox / d050e14678d6af7a6a84d0b8072ac31640dfd058
- 환경 | dbwlghks321-MS-7D77 · Linux-7.0.0-38-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
env -u PYTHONPATH -u AMENT_PREFIX_PATH -u ROS_DISTRO -u CMAKE_PREFIX_PATH /home/dbwlghks321/Documents/Codex/2026-12-12/new-chat-2/isaacsim/python.sh isaacpjt/repair_shop/tools/capture_hardware.py --out /tmp/claude-1000/-home-dbwlghks321-ws-cobot3-pjt/df00e605-8173-4597-ac50-7f18c244b147/scratchpad/rec3 --with-items
```

- 시작 / 종료 | 2026-12-14T15:49:43.340918+00:00 / 2026-12-14T15:50:12.963849+00:00
- 명령 종료 결과 | PASS (0)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | [Errno 21] Is a directory: '/tmp/claude-1000/-home-dbwlghks321-ws-cobot3-pjt/df00e605-8173-4597-ac50-7f18c244b147/scratchpad/rec3'

## 해석과 재현

[실행 명령](commands.sh)과 메타데이터의 환경을 사용한다.
명령 종료 결과를 기준으로 표시했다. 검증 기준별 판정, 원인, 미측정 지표,
이전 Run과의 비교는 실행 담당자가 실제 로그와 측정에 근거해 보완한다.

![실측 그래프](figures/measurements.png)

## 결과 (수동 기록)
- 공구상자 홈을 가로("=", 긴 변 = 차체 좌우 y) → 세로("||", 긴 변 = 차체 앞뒤 x · 팔 방향, 좌우로 나란히)로 변경. 예비 홈은 0.33×0.33 m, 깊이 0.04 m
- 물리 2.0 s 후 공구상자 A/B: 낙하 0.010 m · 수평 이동 1.3 mm / 박스 2개: 낙하 0.010 m · 수평 이동 0.5~0.7 mm (`figures/summary_items.json`)
- 이전 가로 배치 run(hw_pedestal_tray_items, hw_pedestal_tray_usd_items)은 비교용으로 유지
## 한계
- 정지 상태만 확인 · 팔로 한 손가락 파지 → 홈에 넣는 동작은 NOT TESTED (홈 여유 사방 5 mm)

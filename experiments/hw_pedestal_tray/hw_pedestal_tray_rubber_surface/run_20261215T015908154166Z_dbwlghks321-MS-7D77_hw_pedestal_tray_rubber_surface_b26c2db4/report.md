# run_20261215T015908154166Z_dbwlghks321-MS-7D77_hw_pedestal_tray_rubber_surface_b26c2db4

## 목적과 조건

- 목적 | 홈 바닥·벽을 고무 마찰 재질(정지 2.0 / 동적 1.8, 결합 max)로 변경 · 깊이 유지 · j1 360° 회전 중 물체 미끄러짐/기울기 비교
- 가설 | 마찰 증가로 차체 기준 물체 변위가 이전(공구상자 A 10.9 / B 16.0 mm, 박스 14.1 / 16.3 mm)보다 줄고 최대 기울기(B 9.7°)가 늘지 않는다
- 구성 | Isaac Sim 5.1 headless RTX, 240Hz, 홈 깊이 공구상자 0.13 / 박스 0.10 m 유지, 홈 자세 j1 20 deg/s, 비교 기준 = hw_pedestal_tray_chamfer_clr8 run
- 관련 이슈 | N/A
- Git | feat/pedestal-tray-toolbox / 3f678645fc8619755e69e396e964965cc8252cc9
- 환경 | dbwlghks321-MS-7D77 · Linux-7.0.0-38-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
env -u PYTHONPATH -u AMENT_PREFIX_PATH -u ROS_DISTRO -u CMAKE_PREFIX_PATH /home/dbwlghks321/Documents/Codex/2026-12-12/new-chat-2/isaacsim/python.sh isaacpjt/repair_shop/tools/capture_hardware.py --out /tmp/claude-1000/-home-dbwlghks321-ws-cobot3-pjt/df00e605-8173-4597-ac50-7f18c244b147/scratchpad/rec16 --with-items --sweep-j1
```

- 시작 / 종료 | 2026-12-15T01:59:08.203740+00:00 / 2026-12-15T02:01:02.213346+00:00
- 명령 종료 결과 | PASS (0)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | [Errno 2] No such file or directory: '/tmp/claude-1000/-home-dbwlghks321-ws-cobot3-pjt/df00e605-8173-4597-ac50-7f18c244b147/scratchpad/rec16.log'

## 해석과 재현

[실행 명령](commands.sh)과 메타데이터의 환경을 사용한다.
명령 종료 결과를 기준으로 표시했다. 검증 기준별 판정, 원인, 미측정 지표,
이전 Run과의 비교는 실행 담당자가 실제 로그와 측정에 근거해 보완한다.

![실측 그래프](figures/measurements.png)

## 결과 (수동 기록 · 수치는 figures/summary_items.json)
- 변경: 홈 바닥·벽(블록 전 충돌체)에 고무 물리 재질 바인딩 — 정지 마찰 2.0 · 동적 1.8 · 반발 0 · 결합 max(물체 쪽 기본 재질과 결합해도 고무 값 적용). 홈 깊이 유지(공구상자 0.13 · 박스 0.10 m). 시뮬 장면에서 두 로봇 모두 재질 바인딩 확인(`rubber_surface`)
- 비교 (같은 j1 360° 회전, 차체 기준 최대 변위 / 최대 기울기), 직전 run(hw_pedestal_tray_chamfer_clr8) → 이번:
  - 박스 0: 14.1 → **2.8 mm** · 박스 1: 16.3 → **4.6 mm** (위아래 0, 기울기 0.1° / 0.0°) → 5 mm 이내 충족
  - 공구상자 A: 10.9 → 7.8 mm (기울기 0.2°) · B: 16.0 → 14.9 mm (기울기 9.7° → 9.5°)
- 공구상자 B 는 마찰을 올려도 기울기(9.5°)·변위가 거의 그대로 → 미끄러짐이 아니라 홈 안에서 기울어지는(전도) 거동. 마찰만으로는 한계, 여유(TOOLBOX_CLR)·깊이·AMR 반력이 변수
- 팔-물체 최단 거리 36~71 mm(접촉 없음). AMR 밀림 최대 16~31 mm
- 참고: 박스 1 의 `item_final_in_slot=False` 는 당시 판정 문턱(홈 중심 기준 |y| ≤ 0.18 m)이 박스 중심 오프셋(0.18 m)과 같아서 생긴 경계값 오판(변위 4.6 mm · 사진상 홈 안). 도구의 문턱을 0.20 으로 수정(이 run 에는 미적용)
## 한계
- 홈 자세 · j1 20°/s 한 조건. 고무 재질 값(2.0/1.8)은 임의 설정 · 실제 고무 시트 마찰 계수 측정값이 아님. 높은 마찰이 삽입(끼임)에 주는 영향은 NOT TESTED

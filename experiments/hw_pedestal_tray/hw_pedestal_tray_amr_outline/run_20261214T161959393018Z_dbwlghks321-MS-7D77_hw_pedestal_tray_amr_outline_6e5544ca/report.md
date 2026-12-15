# run_20261214T161959393018Z_dbwlghks321-MS-7D77_hw_pedestal_tray_amr_outline_6e5544ca

## 목적과 조건

- 목적 | 페데스탈 평면을 AMR 윗면 윤곽(모서리 깎임) 다각형으로 맞춤 · 홈 위치 조정 후 안착 확인
- 가설 | 블록 윤곽 ⊆ AMR 윤곽 - 5 mm, 홈 안착 낙하 1cm · 수평이동 <5mm
- 구성 | Isaac Sim 5.1 headless RTX, 240Hz, pedestal USD 참조
- 관련 이슈 | N/A
- Git | feat/pedestal-tray-toolbox / 55988b56d577cd9877f793c82e34338e5480a65b
- 환경 | dbwlghks321-MS-7D77 · Linux-7.0.0-38-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
env -u PYTHONPATH -u AMENT_PREFIX_PATH -u ROS_DISTRO -u CMAKE_PREFIX_PATH /home/dbwlghks321/Documents/Codex/2026-12-12/new-chat-2/isaacsim/python.sh isaacpjt/repair_shop/tools/capture_hardware.py --out /tmp/claude-1000/-home-dbwlghks321-ws-cobot3-pjt/df00e605-8173-4597-ac50-7f18c244b147/scratchpad/rec5 --with-items
```

- 시작 / 종료 | 2026-12-14T16:19:59.430830+00:00 / 2026-12-14T16:20:31.772782+00:00
- 명령 종료 결과 | PASS (0)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | [Errno 21] Is a directory: '/tmp/claude-1000/-home-dbwlghks321-ws-cobot3-pjt/df00e605-8173-4597-ac50-7f18c244b147/scratchpad/rec5'

## 해석과 재현

[실행 명령](commands.sh)과 메타데이터의 환경을 사용한다.
명령 종료 결과를 기준으로 표시했다. 검증 기준별 판정, 원인, 미측정 지표,
이전 Run과의 비교는 실행 담당자가 실제 로그와 측정에 근거해 보완한다.

![실측 그래프](figures/measurements.png)

## 결과 (수동 기록)
- 직사각형 블록은 AMR 의 좁아지는 앞뒤 끝 · 둥근 모서리에서 튀어나옴 (AMR 윗면 윤곽: 앞뒤 끝은 x ±0.466 에서 폭 ±0.05 m 뿐, (±0.408, ±0.29) → (±0.235, ±0.397) 로 둥글게 이어짐)
- 블록 평면을 차체 상부 메시(상판 아래 0.13 m 이내)의 볼록껍질 − 5 mm 다각형으로 변경 (볼록 다각형 기둥 + convexHull 충돌체). 높이 0.247 m 동일
- 윤곽이 좁아지는 구간을 피해 홈을 앞쪽으로 이동 (mid_mount x: 공구상자·예비 홈 −0.56…−0.23, 흡착 홈 −0.58…−0.12). 홈 네 모서리가 윤곽 안에 들어오는지 생성 시 검사
- 물리 2.0 s 후 공구상자 A/B 낙하 0.010 · 수평 0.7~0.8 mm / 박스 2개 낙하 0.010 · 수평 0.2~0.5 mm
## 한계
- 윤곽은 상판 아래 0.13 m 구간의 평면 투영. 더 아래(바퀴 · 하부 몸통)는 비교하지 않음 · 정지 상태만 확인

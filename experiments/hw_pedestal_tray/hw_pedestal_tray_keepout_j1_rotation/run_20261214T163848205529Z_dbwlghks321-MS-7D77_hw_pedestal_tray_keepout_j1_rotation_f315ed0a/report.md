# run_20261214T163848205529Z_dbwlghks321-MS-7D77_hw_pedestal_tray_keepout_j1_rotation_f315ed0a

## 목적과 조건

- 목적 | 공구상자 홈·박스 홈을 j1 쓸림 반경(0.272 m) 밖으로 이동 후, 물체를 넣은 채 홈 자세에서 j1 360° 회전 · 팔-물체 최단 거리와 물체 변위(차체 기준) 측정
- 가설 | 팔이 물체에 닿지 않고(최단 거리>0), 물체는 차체 기준 5 mm 넘게 밀리지 않는다
- 구성 | Isaac Sim 5.1 headless RTX, 240Hz sim time, 홈 자세 [0,-95,130,55,90,0] deg, j1 2도/0.1s(20 deg/s), 박스 0.26x0.34x0.30 m 3 kg x2, 공구상자 A/B 0.8 kg
- 관련 이슈 | N/A
- Git | feat/pedestal-tray-toolbox / 519f27546bb0cb495ec69a57b16af16230a4cb68
- 환경 | dbwlghks321-MS-7D77 · Linux-7.0.0-38-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
env -u PYTHONPATH -u AMENT_PREFIX_PATH -u ROS_DISTRO -u CMAKE_PREFIX_PATH /home/dbwlghks321/Documents/Codex/2026-12-12/new-chat-2/isaacsim/python.sh isaacpjt/repair_shop/tools/capture_hardware.py --out /tmp/claude-1000/-home-dbwlghks321-ws-cobot3-pjt/df00e605-8173-4597-ac50-7f18c244b147/scratchpad/rec11 --with-items --sweep-j1
```

- 시작 / 종료 | 2026-12-14T16:38:48.241466+00:00 / 2026-12-14T16:40:55.814492+00:00
- 명령 종료 결과 | PASS (0)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | [Errno 2] No such file or directory: '/tmp/claude-1000/-home-dbwlghks321-ws-cobot3-pjt/df00e605-8173-4597-ac50-7f18c244b147/scratchpad/rec11.log'

## 해석과 재현

[실행 명령](commands.sh)과 메타데이터의 환경을 사용한다.
명령 종료 결과를 기준으로 표시했다. 검증 기준별 판정, 원인, 미측정 지표,
이전 Run과의 비교는 실행 담당자가 실제 로그와 측정에 근거해 보완한다.

![실측 그래프](figures/measurements.png)

## 결과 (수동 기록 · 수치는 figures/summary_items.json 의 j1_sweep)
- j1 쓸림 반경 0.272 m (홈 자세, 상완 하부가 결정 · hw_pedestal_tray_j1_sweep_radius run). 홈은 반경+28 mm(0.300 m) 밖으로 이동, 생성 시 검사
- 팔-물체 최단 거리(j1 0→360°, 2° 간격): 공구상자 A 72.6 mm, B 31.2 mm / 박스 31.3 · 34.4 mm → **접촉 없음** (모두 양수)
- 물체 변위(차체 기준 최대): 공구상자 A 10.8 · B 19.1 mm (B 는 위로 16.4 mm 뜸) / 박스 14.1 · 16.3 mm (위아래 0). → **가설 후반(5 mm 이내) 불충족**
- 원인 추정: j1 회전 반력으로 AMR 이 최대 25.8~35.9 mm 밀리고(바퀴 자유), 홈 여유(사방 5 mm · 박스 쪽은 더 큼) 안에서 물체가 미끄러짐. 팔 접촉은 최단 거리로 배제. 반력/흔들림 완화는 NOT TESTED
## 한계
- 홈 자세·j1 20°/s 한 조건만. 다른 팔 자세(집기 동작 중)는 NOT TESTED. 팔 메시 정점 기준 거리(표면 사이 거리는 정점 간격만큼 과대평가 가능)
- 이동 전 공구상자 홈 배치(j1 축에서 0.23 m)는 정적 계산상 반경 안 → 시뮬 비교 run 은 없음(NOT TESTED)

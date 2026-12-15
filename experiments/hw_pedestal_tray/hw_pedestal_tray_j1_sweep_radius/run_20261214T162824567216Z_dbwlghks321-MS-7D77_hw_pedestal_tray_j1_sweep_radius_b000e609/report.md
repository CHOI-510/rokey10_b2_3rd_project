# run_20261214T162824567216Z_dbwlghks321-MS-7D77_hw_pedestal_tray_j1_sweep_radius_b000e609

## 목적과 조건

- 목적 | 홈 자세에서 j1 회전 시 팔 아래쪽(박스 높이 0.20 m 이하)이 쓸고 가는 반경 측정
- 가설 | 손목/그리퍼는 박스 높이 위, 상완 하부가 반경을 결정
- 구성 | Isaac Sim 5.1 headless, robot3, 홈 자세 [0,-95,130,55,90,0] deg
- 관련 이슈 | N/A
- Git | feat/pedestal-tray-toolbox / 519f27546bb0cb495ec69a57b16af16230a4cb68
- 환경 | dbwlghks321-MS-7D77 · Linux-7.0.0-38-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
env -u PYTHONPATH -u AMENT_PREFIX_PATH -u ROS_DISTRO -u CMAKE_PREFIX_PATH /home/dbwlghks321/Documents/Codex/2026-12-12/new-chat-2/isaacsim/python.sh isaacpjt/repair_shop/tools/measure_arm_sweep.py --out /tmp/claude-1000/-home-dbwlghks321-ws-cobot3-pjt/df00e605-8173-4597-ac50-7f18c244b147/scratchpad/rec6s/sweep.json
```

- 시작 / 종료 | 2026-12-14T16:28:24.610463+00:00 / 2026-12-14T16:28:56.195059+00:00
- 명령 종료 결과 | PASS (0)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | [Errno 21] Is a directory: '/tmp/claude-1000/-home-dbwlghks321-ws-cobot3-pjt/df00e605-8173-4597-ac50-7f18c244b147/scratchpad/rec6s'

## 해석과 재현

[실행 명령](commands.sh)과 메타데이터의 환경을 사용한다.
명령 종료 결과를 기준으로 표시했다. 검증 기준별 판정, 원인, 미측정 지표,
이전 Run과의 비교는 실행 담당자가 실제 로그와 측정에 근거해 보완한다.

![실측 그래프](figures/measurements.png)

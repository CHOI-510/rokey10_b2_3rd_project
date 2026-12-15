# run_20261214T152120667578Z_dbwlghks321-MS-7D77_hw_pedestal_tray_base_bcc0b585

## 목적과 조건

- 목적 | 일체형 페데스탈+트레이 홈 하드웨어 외형 확인 캡처 (base)
- 가설 | 투핑거 홈에 공구상자 A/B, 흡착 홈에 0.45x0.35x0.30 박스 2개가 관통 없이 안착(낙하≈초기간격 1cm, 수평이동<5mm)
- 구성 | Isaac Sim 5.1 headless RTX, 240Hz, sim_config.yaml unified_env pedestal=tray, robot1=gripper robot3=suction
- 관련 이슈 | N/A
- Git | feat/pedestal-tray-toolbox / 4efe26ad84e1b498e2c009f598fec90aa0d95070
- 환경 | dbwlghks321-MS-7D77 · Linux-7.0.0-38-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
env -u PYTHONPATH -u AMENT_PREFIX_PATH -u ROS_DISTRO -u CMAKE_PREFIX_PATH /home/dbwlghks321/Documents/Codex/2026-12-12/new-chat-2/isaacsim/python.sh isaacpjt/repair_shop/tools/capture_hardware.py --out /tmp/claude-1000/-home-dbwlghks321-ws-cobot3-pjt/df00e605-8173-4597-ac50-7f18c244b147/scratchpad/rec_base
```

- 시작 / 종료 | 2026-12-14T15:21:20.705875+00:00 / 2026-12-14T15:21:42.877762+00:00
- 명령 종료 결과 | PASS (0)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | [Errno 21] Is a directory: '/tmp/claude-1000/-home-dbwlghks321-ws-cobot3-pjt/df00e605-8173-4597-ac50-7f18c244b147/scratchpad/rec_base'

## 해석과 재현

[실행 명령](commands.sh)과 메타데이터의 환경을 사용한다.
명령 종료 결과를 기준으로 표시했다. 검증 기준별 판정, 원인, 미측정 지표,
이전 Run과의 비교는 실행 담당자가 실제 로그와 측정에 근거해 보완한다.

![실측 그래프](figures/measurements.png)

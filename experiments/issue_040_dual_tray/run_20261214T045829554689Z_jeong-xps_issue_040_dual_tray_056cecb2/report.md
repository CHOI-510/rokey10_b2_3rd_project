# run_20261214T045829554689Z_jeong-xps_issue_040_dual_tray_056cecb2

## 목적과 조건

- 목적 | 두 로봇 자기 트레이 안착 확인 후 PICK 성공 및 PLACE 역방향 재파지 선택
- 가설 | N/A
- 구성 | ROS Jazzy CPU/Fake, Isaac Sim 미실행
- 관련 이슈 | 40
- Git | verify/pr40-dual-tray-grasp / 552adfc05d41bea194c02b52cc0404a501cfe008
- 환경 | jeong-xps · Linux-7.0.0-44-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
bash -c 'source /opt/ros/jazzy/setup.bash && export PYTHONPATH="$PWD/repair_common:${PYTHONPATH:-}" && python3 --version && python3 -m compileall -q isaacpjt/repair_shop && python3 -m pytest -q repair_bringup/test/test_spawn_bringup.py && bash test.sh'
```

- 시작 / 종료 | 2026-12-14T04:58:29.616067+00:00 / 2026-12-14T04:58:57.601549+00:00
- 명령 종료 결과 | PASS (0)
- 원본 로그 | `/home/eunjeong/repair_pr_integration/physical-grasp-integration/experiments/issue_040_dual_tray/run_20261214T045829554689Z_jeong-xps_issue_040_dual_tray_056cecb2/logs/stdout-stderr.log` (317 bytes, 개발 노트북 로컬)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | 없음

## 해석과 재현

- bringup 26개, 기본 단위 107개 통과. 두 로봇이 같은 명령 ID를 사용해도 결과가 분리됐다. 다른 트레이에 있는 물체로 PICK 성공을 반환하지 않았고 PLACE 실행 전에 자기 트레이의 물체를 확인했다. 실제 #40 단계 구성에서 PLACE는 트레이 관측·닫기·들기·작업대 놓기를 선택했다. Fake 시간에서 PICK 2.000 s, PLACE 2.000 s 중첩. [시각 원본](fake_tray_timing.json).
- 벽시계 27.98 s. [시스템 표본](resources.csv).
- 실제 그립력, 물리 안착, 이동 중 트레이 유지, 재파지, 실제 두 대 실행 중첩은 NOT TESTED.
- [실행 명령](commands.sh), [시험 설정](config/pr40.yaml), [소스 diff](source.diff).

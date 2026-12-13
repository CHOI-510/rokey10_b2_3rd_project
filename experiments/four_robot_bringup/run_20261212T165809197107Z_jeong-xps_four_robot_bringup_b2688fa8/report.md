# run_20261212T165809197107Z_jeong-xps_four_robot_bringup_b2688fa8

## 목적과 조건

- 목적 | 최종 CPU 회귀, 리레이 ROS 메시지 및 초기화 정리
- 가설 | 단절 및 불일치 차단, 복구 재개 방지, 센서 실패 시 정리
- 구성 | Jazzy, domain 158 localhost, CPU mock 및 같은 프로세스 ROS, Isaac 미실행
- 관련 이슈 | #30
- Git | agent/four-robot-bringup / 997a7d2b3bdd3ba40a92b6da50c2213c80a52729
- 환경 | jeong-xps · Linux-7.0.0-44-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
bash -c 'source /opt/ros/jazzy/setup.bash && export PYTHONPATH="$PWD/repair_common:$PWD/isaacpjt/repair_shop:$PWD/repair_navigation:$PYTHONPATH" && python3 -m pytest -q repair_bringup/test/test_spawn_bringup.py repair_navigation/test repair_common/test/test_config.py isaacpjt/repair_shop/test && python3 -m py_compile isaacpjt/repair_shop/{run_sim,spawn}.py repair_bringup/launch/{robot,pc_a,pc_a_integration}.launch.py repair_navigation/repair_navigation/{drive_gate,move_to_server,terminal_alignment}.py && git diff --check && python3 "${EXPERIMENT_RUN_DIR}/config/repair-drive-dds.py"'
```

- 시작 / 종료 | 2026-12-12T16:58:09.256880+00:00 / 2026-12-12T16:58:18.116092+00:00
- 명령 종료 결과 | PASS (0)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | 없음

## 해석과 재현

[실행 명령](commands.sh)과 메타데이터의 환경을 사용한다.
명령 종료 결과를 기준으로 표시했다. 검증 기준별 판정, 원인, 미측정 지표,
이전 Run과의 비교는 실행 담당자가 실제 로그와 측정에 근거해 보완한다.

![실측 그래프](figures/measurements.png)

## 적용 범위

CPU에서 ROS 메시지, mock 또는 ROS 프로세스를 사용했다. 실행 명령과 원본
출력을 각각 commands.sh와 logs/stdout-stderr.log에 보존했다. 시험별 비교는
HANDOFF_SPAWN.md의 후속 CPU 증거 표에 있다. 물리 위치, 정지 거리,
센서·TF 실제 지연 및 GPU VRAM은 N/A이며 실제 Isaac/Nav2/FSM 통합은
NOT TESTED다.

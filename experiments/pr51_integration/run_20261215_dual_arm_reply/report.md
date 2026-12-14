# 2026-12-15 2대 팔 응답 수정 확인

- 기록 ID `run_20261215_dual_arm_reply`. SHA `0078aa1`, 브랜치 `fix-arm-reply`, 시작 시 dirty 0. 01:57:59–02:08:46 KST, 1회.
- RTX 2060 12GB, 580.196.07, Isaac Sim 5.1.0, ROS 2 Jazzy, `ROS_DOMAIN_ID=143`, headless, robot1·robot2, reservations, YOLO CPU(`depth_fallback off`). GUI·Web 끔.
- 가설: 손목 카메라 브리지가 접기 중 `homing`을 꺼 `arm_result`가 유실된다. 수정 후에는 두 로봇의 pick 응답이 발행된다.
- 재현: [실행 매뉴얼](../../../docs/PR51_RUNBOOK.md)의 구성에 `--robots robot1,robot2` 후 `cli request driver --workplace lift_1 --robots robot1`, `cli request wrench --workplace lift_2 --robots robot2`. 실행 스크립트 `/tmp/int3/run.sh`(종료 코드 0, 시험 판정 아님).

## 결과: 팔 응답 구간 PASS, 전체 작업 FAIL (2건)

| 로봇 | 명령 | arm_result | 명령→응답 (wall) |
|---|---|---|---:|
| robot2 | pick wrench | `ok` | 102.3 s |
| robot1 | pick driver | `ok` | 100.6 s |
| robot1 | place tray | `fail home_failed` | 149.1 s |

- T002(robot2): pick 후 `lift_2_tray` 이동 실패. Nav2 `Failed to make progress` 3회. 이 수정 범위 밖이며 원인 미분석.
- T001(robot1): 운반 후 `place tray`가 `timeout_place_side_down`, 이어서 접기가 20 s(wall) 안에 끝나지 않아 `home_failed`. 관제는 재인식·재시도 없이 FAILED(확인 필요).
  접기 지연인지 충돌인지는 미확인. 종료 텔레메트리의 driver z=0.815 m, `held_in_base_tray=false`.
- sim_time 205.8 s / wall 약 615 s (실시간의 약 1/3, 시작 시각 기준 추정).

## 증거와 한계

- 원본(로컬 `/tmp/int3/`, 공유되지 않음, 약 62 MB): `isaac.log`, `pc_a.log`, `pc_b.log`, `vision.log`, `status.log`, `telemetry.json`, `repair.db`, `bag/`.
- bag은 강제 종료돼 `ros2 bag reindex`로 복구했다. 끝부분이 없어 `place tray` 응답은 `pc_a.log`로 확인했다. bag의 `arm_result`는 robot1 1건, robot2 1건.
- bag에 손목 카메라 토픽을 넣지 않았다. 상시 구독자가 있는 조건의 실주행은 NOT TESTED(단위 테스트만).
- 작업장 회수, rack 반납, 2대 전체 사이클 완주: NOT TESTED.

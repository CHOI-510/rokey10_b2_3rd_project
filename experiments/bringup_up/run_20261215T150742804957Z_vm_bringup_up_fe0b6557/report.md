# run_20261215T150742804957Z_vm_bringup_up_fe0b6557

## 목적과 조건

- 목적 | up.launch.py 배치 해석(deploy.yaml) 회귀 · 전체 단위 테스트
- 가설 | N/A
- 구성 | ROS 없음 · pytest (launch 실행은 ROS 환경 필요)
- 관련 이슈 | 84
- Git | feat-84-bringup-up / 0adbe39061d0689235331f454ebd74df0280ffdb
- 환경 | vm · Linux-6.18.44-fc-v1782-x86_64-with-glibc2.39

## 실행과 관측

```bash
./test.sh
```

- 시작 / 종료 | 2026-12-15T15:07:42.849002+00:00 / 2026-12-15T15:08:21.209383+00:00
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

## 결과 (사람 작성)
- `deploy.yaml`: 배치 5개(solo · two · three · three_nav · three_split) · 역할 5개(sim · nav · arm · vision · control) · PC 별 로봇 분할
- `deploy.py` 검사: sim · vision · control 은 PC 한 대 · 로봇마다 nav · arm 담당 PC 정확히 한 대 · 모르는 역할 · 없는 PC 거절 · IP 로 host 자동 선택
- `up.launch.py`: 1단계 Isaac(run_isaac.sh) · 장비 · 협동 브리지 · 관제(pc_b 또는 rmf) → `wait_ready`(/clock · /robotN/scan) 통과 뒤 2단계 robot.launch(nav · manip 스위치) · pc_c
- 결과: `./test.sh` 316 passed · 3 skipped (+5 test_deploy)
- NOT TESTED: ROS 환경에서 `ros2 launch` 실제 실행(이 VM 에 ROS 없음 · 구문 검사만) · ROS 가 source 된 셸에서 run_isaac.sh 를 launch 자식으로 띄우기 · wait_ready 게이트 · 여러 PC 분할 실행 · 비전 카메라 토픽의 유선 대역폭

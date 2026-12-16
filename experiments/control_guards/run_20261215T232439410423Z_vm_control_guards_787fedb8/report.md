# run_20261215T232439410423Z_vm_control_guards_787fedb8

## 목적과 조건

- 목적 | 범퍼 접수 경로 · 복귀 명령 · 피난점 · 협동 복구 4건 회귀
- 가설 | 수정 전 main 에서 실패하는 시험이 통과하고 기존 시험이 유지된다
- 구성 | ROS 없음 · pytest 단위 (FakeNode)
- 관련 이슈 | #84
- Git | fix-84-control-guards / f9d33808474641249d1406b6c186c26e35c32f67
- 환경 | vm · Linux-6.18.44-fc-v1782-x86_64-with-glibc2.39

## 실행과 관측

```bash
./test.sh
```

- 시작 / 종료 | 2026-12-15T23:24:39.488878+00:00 / 2026-12-15T23:25:20.060670+00:00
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
- `./test.sh` 335 passed · 3 skipped (수정 전 main ac03ec3 은 316 passed · 3 skipped, 신규 19).
- 신규 `test_control_guards.py` 18개를 수정 전 main 에서 돌리면 17 failed · 1 passed (남은 1개는 기존 동작 유지 확인).
- NOT TESTED: ROS 2 프로세스 · Fake bringup · Isaac · `tools/experiment/check_cooperative_transport.py` (수정했으나 이 환경에 ROS 없음).

## 추가 확인 2026-12-16 · ROS 2 Jazzy (RoboStack conda · Python 3.12 · Isaac 없음)
이 PR 과 `fix-84-vehicle-hold` 를 임시로 합친 상태에서 실행했다.
- `colcon build` 11/11 패키지 완료.
- 단위 시험 343 passed · 0 skipped. ROS 가 있으면 켜지는 `test_bumper_supply_and_dispose_use_cooperative_runner` 가 main 에서도 실패하고 있어 옛 장소 이름을 고쳤다.
- `./test.sh --smoke` 통과.
- Fake bringup: `/work/request`(CLI)와 `/ops/command`(GUI · 웹이 쓰는 서비스) 범퍼 요청이 같은 BUMPER_SUPPLY · robot1/robot2 로 SUCCESS.
- `check_cooperative_transport.py` 7/7 PASS.
- `coop_recover`: 끝나지 않은 작업이 있는 DB 로 관제 시작 거절 → 보기 → `--confirm` 으로 닫음 → 관제 시작. 관제가 켜져 있으면 거절.
- NOT TESTED: GUI · 웹 화면에서 버튼을 직접 누르는 것 · Isaac.

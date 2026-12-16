# run_20261215T232738077520Z_vm_vehicle_hold_62a12794

## 목적과 조건

- 목적 | 차량 실패 · 정지 시 동선 구역 잠금 유지와 위치 확인 해제 회귀
- 가설 | 출발한 차가 멈추면 확인 전까지 구역이 잠겨 있고 기존 시험이 유지된다
- 구성 | ROS 없음 · pytest 단위 (FakeClient)
- 관련 이슈 | #84
- Git | fix-84-vehicle-hold / 96aec4aca9ac5e583a65450c50cae14884e23ef1
- 환경 | vm · Linux-6.18.44-fc-v1782-x86_64-with-glibc2.39

## 실행과 관측

```bash
./test.sh
```

- 시작 / 종료 | 2026-12-15T23:27:38.156734+00:00 / 2026-12-15T23:28:17.125505+00:00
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
- `./test.sh` 319 passed · 3 skipped (수정 전 main ac03ec3 은 316 · 3). 기존 `test_route_released_on_failure_and_stop` 은 정책이 바뀌어 새 시험으로 대체했다.
- 바뀐 시험 파일을 수정 전 main 에서 돌리면 5 failed · 22 passed · 3 skipped.
- `fix-84-control-guards` 와 합친 상태: 338 passed · 3 skipped · 충돌 없음.
- `experiment_index.csv` 는 두 PR 충돌을 피하려고 갱신하지 않았다 (병합 후 rebuild 필요).
- NOT TESTED: ROS 2 프로세스 · Fake bringup · GUI/웹 화면 · Isaac 차량.

## 추가 확인 2026-12-16 · ROS 2 Jazzy (RoboStack conda · Python 3.12 · Isaac 없음)
코드 검토에서 나온 2건을 고쳤다: 확인 전 차량을 입고 완료(PARKED)로 보던 것, 다른 리프트로 보낸 명령이 걸쳐 있던 리프트의 보호를 지우던 것. 새 시험 2개는 수정 전 실패 · 수정 후 통과.

`fix-84-control-guards` 와 임시로 합친 상태에서:
- `colcon build` 11/11 패키지 완료 · 단위 시험 343 passed · 0 skipped · `./test.sh --smoke` 통과.
- Fake bringup 차량 시나리오 (한 ROS 노드에서 서비스 호출):

| 순서 | 결과 |
|---|---|
| car_1 입고(lift_1) 중 정지 | car_1 FAILED · lift_1 작업장 MOVING (PARKED 아님) |
| car_1 을 lift_2 로 · car_2 입고 · lift_1 올리기 | 모두 거절 |
| 다른 차가 있는 parking_2 로 위치 확인 | 거절 |
| parking_1 로 위치 확인 | 수락 · 구역 해제 · lift_1 작업장 EMPTY |
| car_2 → lift_2 · car_1 → lift_1 | 둘 다 PARKED |

- 첫 시도에서는 launch 두 개를 2코어에서 같이 돌리는 동안 CLI 응답이 시간 초과된 적이 있다. 하나만 켜고 다시 했을 때는 모두 90 ms 안에 응답했다. 원인은 따로 확인하지 않았다.
- NOT TESTED: GUI · 웹 화면에서 버튼을 직접 누르는 것 · Isaac 차량.

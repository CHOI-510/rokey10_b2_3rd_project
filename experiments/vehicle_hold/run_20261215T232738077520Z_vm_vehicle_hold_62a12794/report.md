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

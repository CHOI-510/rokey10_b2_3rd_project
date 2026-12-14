# Fake 2대: rmf 와 reservations 비교 (CPU · 실제 RMF Schedule · Fake 주행)

가설: `move_backend:=rmf` 에서 소환 · 두 로봇 동시 이동 · 작업 취소가 기존 MoveTo 로 동작한다. 각 1회(n=1).

| 항목 (wall s, DB task_steps) | reservations | rmf |
|---|---|---|
| robot1 → lift_1_wait | 26.5 | 41.3 |
| robot1 → stock_wait (동시) | 22.1 | 35.5 |
| robot2 → waste_wait (동시) | 40.0 | 87.0 |

- 두 백엔드 모두 두 `move_to` 가 동시에 active 였고 작업 취소 후 `charge_A` 로 복귀했다. rmf 원장 5건은 모두 닫혔다.
- Fake 주행은 직선이고 RMF 는 graph lane 을 따르므로 시간 차이는 실주행 성능 비교가 아니다.
- NOT TESTED: Isaac 실주행(다른 세션이 GPU 사용), TF 위치 경로, E-stop 실행 흐름, 경합 협상 재계획.
- 첫 빌드는 시험 스크립트에서 `repair_gui` 를 빠뜨려 실패했고, 추가 후 다시 실행했다.

재현: 빈 폴더에 `probe.py` · `inside.sh` 와 `adapter/`(repair_rmf `bafe4f9` archive)를 두고
`docker run --rm --network none -v <repo>:/repo:ro -v <폴더>:/work --entrypoint bash repair-rmf:jazzy /work/inside.sh`.

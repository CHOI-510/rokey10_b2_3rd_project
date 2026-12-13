# D7 · D11 복구 인계

- `RepairDB.task_finished`는 처음 커밋한 종결 결과만 기록한다. 같은 결과 재처리는 기존 레코드를 보존하고, 상충 결과는 거절한다. `ScenarioRunner`와 D10 Fake executor는 DB 반영 뒤 종결 상태를 게시한다. FSM의 기존 DB 쓰기 실패 시 종료 동작은 유지한다.
- `EquipmentManager`는 RMF 모드에서 복원된 잠금의 장비에 목표 상태를 구독한다. 서버나 상태가 불명확한 동안 같은 장비의 새 명령을 거절한다. 활성 목표는 전용 장비 액션 서버에서 취소를 요청한다. 취소 확인만으로 구역 잠금을 해제하지 않는다.
- `RmfBackend`는 원장에 기록된 완료 Booking, RMF 종결, 목표 정지, 최신 pose를 대조한다. 확인 후에만 위치 예약을 정리하고, 미해제 Booking은 완료로 기록한다. D7의 fleet 단일 transit 조건을 보존한다. `repair_interfaces` 및 D12 요청 계약은 그대로다.

## 재현

협동3 전용 브랜치 작업 경로에서 실행한다. 스크립트는 repair_rmf QA 커밋에서 원래 `tests/recovery_qa/run.sh`를 꺼내 일회성 overlay로 실행한다. 기존 QA worktree는 읽기 전용으로 사용한다.

```bash
qa=/home/eunjeong/repair_rmf_ws/worktrees/codex4-l23-recovery
bash tools/recovery_qa/verify.sh "$qa"
```

전체 회귀 재현

```bash
out=$(mktemp -d /tmp/repair-rmf-recovery-regression.XXXXXXXX)
docker run --rm --network none --user "$(id -u):$(id -g)" \
  --mount "type=bind,src=$PWD,dst=/coop,readonly" \
  --mount "type=bind,src=$qa,dst=/repo,readonly" \
  --mount "type=bind,src=$out,dst=/out" \
  -e PYTHONDONTWRITEBYTECODE=1 -e PYTHONPATH=/repo \
  -e ROS_DOMAIN_ID=141 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  -w /out repair-rmf:jazzy python3 -m pytest -p no:cacheprovider \
  --basetemp=/out/pytest -q /coop/repair_control/test /coop/repair_database/test \
  /repo/tests/test_ownership.py
```

수정 전후 원본 JSON·로그·실행 경로는 메타데이터에 기록했다. 절대 경로의 원본 파일은 실행 호스트에만 있고, 공유용 JSON에서 임의 Booking ID, 내부 라벨 및 타임스탬프를 생략했다. [시험 결과](REPORT.md) · [실행 메타데이터](evidence/metadata.json)

# RMF move_mode 인자 · Fake 2대 검증

- 목적: `rmf.launch.py move_mode:=true` 일 때 adapter 가 보낸 MoveTo.mode 를 Fake 서버 쪽에서 직접 확인하고, 기본(false)은 이전과 같은지 확인.
- 조건: Docker `repair-rmf:jazzy` `--network none` · ROS_DOMAIN_ID 152 · adapter `c388eb3` · base `bf15de0` · robot2 → `tool_rack_wait` 1회씩 · Fake 주행(실물리 아님).
- 결과: `move_mode:=true` → Fake 서버가 경유 5곳 `TRANSIT`, 마지막 `FINAL` 수신 (`true-fake-mode.log`). `false` → 6건 모두 `mode=''` (`false-fake-mode.log`), 이동 완료. adapter NAVIGATE 로그의 name/final/mode 와 일치.
- 한계: 로봇 1대 · 경로 1개 · 1회. WAIT 미구현. 같은 이름 경유점은 FINAL 로 모호. 실주행 NOT TESTED.
- 재현: `inside.sh` 를 repo(:/repo:ro) · adapter(c388eb3, /work/adapter) · `probe.py` 와 함께 Docker 에서 실행. 원본 stdout/stderr 는 `run.out`(요약)만 보관, 긴 로그는 로컬 `/tmp/rmf_mode_b`.
- 별도: `tests/*_e2e.py` 중 control_backend_e2e(rmf)·control_restart_e2e 는 adapter `82793bb`(mode 이전)에서도 같은 이유("RMF 사용 불가")로 실패 → 최신 관제와 안 맞는 기존 시험, mode 무관.

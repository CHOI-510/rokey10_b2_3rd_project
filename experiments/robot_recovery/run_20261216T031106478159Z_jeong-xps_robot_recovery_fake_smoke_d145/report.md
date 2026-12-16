# run_20261216T031106478159Z_jeong-xps_robot_recovery_fake_smoke_d145

## 목적 및 조건

- 목적: Recovery 기능을 포함한 전체 관제 Fake 회귀 smoke
- 환경: Ubuntu/glibc 2.39, Python 3.12.3, ROS 2 Jazzy, `gui:=false`, Fake 이동·팔·비전 서버
- 격리: `ROS_DOMAIN_ID=145`, DB와 ROS 로그 `/tmp/repair-robot-recovery-smoke/`; 요청한 domain 142는 사용하지 않음
- 가설: 서비스 타입과 수정된 관제에서 기존 2대 작업 사이클이 끝까지 유지됨
- Git: `feat-robot-recovery`, dirty source snapshot은 [config](config/)와 [diff](config.diff)

## 결과

- PASS, 종료 코드 0. `./test.sh --smoke` 안의 전체 단위 회귀 348건 통과
- Fake 작업 T001: 로봇 2대 배정 → 운반 → `ASSISTING` → `WorkDone` → 회수 → `SUCCESS`
- 외부 RMF fleet adapter와의 실제 연결은 NOT TESTED. 기존 MoveTo 서비스 계약을 유지함
- Isaac·실로봇 물리 시험은 NOT TESTED. 물리 시간·주행 오차·배터리 실측은 N/A
- ROS clock의 콘솔 기록으로 launch 시작 시각은 2026-12-16 03:11:06 UTC. smoke 프로세스 종료 시각은 기록하지 못함(null)
- 원본 launch log 7,214 bytes: `/tmp/repair-robot-recovery-smoke/repair_smoke_launch.log` (호스트 로컬, 공유 스토리지가 아님)
- Fake DB: `/tmp/repair-robot-recovery-smoke/repair_fake.db` (호스트 로컬, 이후 재실행 때 덮어쓸 수 있음)

## 재현

```bash
bash experiments/robot_recovery/run_20261216T031106478159Z_jeong-xps_robot_recovery_fake_smoke_d145/commands.sh
```

합격 기준은 종료 코드 0, 전체 테스트 PASS, 출력 `SUCCESS · 완료` 및 `통과 ✔`이다. Fake는 실제 물리·외부 adapter 동작을 검증하지 않는다.

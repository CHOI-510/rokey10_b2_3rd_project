# 주행 최종 통합 인수인계 (agent/nav-integration)

> 이 문서는 통합 이전의 진행·검증 기록이다. 현재 상태는 [PR #51 통합 상태](docs/PR51_BASELINE.md) · [실행 매뉴얼](docs/PR51_RUNBOOK.md)를 참고한다.

로컬 브랜치만 존재 (push/PR/main 병합 없음). 상세 결과: [experiments/nav_integration/comparison_report.md](experiments/nav_integration/comparison_report.md),
GPU 절차: [docs/NAV_INTEGRATION_GPU.md](docs/NAV_INTEGRATION_GPU.md).

- 병합: P1(`feat-sensor-odom` 9c59049, P0 4f76a38 포함) 위에 `agent/sensor-input` 8db3177, `agent/four-robot-bringup` 531d734, `agent/nav-validation` 478025f. 충돌 없음, P0/P1 안정화 누락 없음.
- 신규: DriveGate가 센서 모드에서 `/clock` 역행 시 EKF `<ns>/reset`(Empty) 호출, 미확인 동안 주행 차단.
- GT 기본(`sensor_odom:=false`)과 센서 모드(`true` + 검증된 wheel YAML) 모두 launch 확인.
- RMF(`origin/feat-26-rmf-l23` 4bd9bc1): 읽기 전용 확인. 변경 파일 겹침 없음, 시험 병합 충돌 없음(abort), MoveTo/ROS 인터페이스 불변. reset 대기 중 MoveTo abort는 RMF 쪽에서 실패·취소 경로로 처리되어야 함(실가동 NOT TESTED).

## 미해결 (타 담당 전달, 본 통합에서 수정하지 않음)
- Control: `status_monitor` AMCL 중단 시 마지막 좌표 유지(OFFLINE 표시 정책).
- Bringup: `robots:=robot1,robot1` 중복 ID 미거부.
- Control: 목표 예약이 MoveTo 실패 뒤에도 유지(의도된 안전 동작, UI 표시 필요).
- Web launch의 고정 TMPDIR 하위 디렉터리 동시 실행 충돌 가능.
- 센서 계수(`wheel_rate_matrix`, 구름 반경)는 USD_PARAMETER_UNCONFIRMED. 운영 YAML은 의도적으로 비어 있음.

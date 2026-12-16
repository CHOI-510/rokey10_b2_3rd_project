# RMF P0 motion / TF / stop 검증

## 목적과 결론

기준 `ad9b8a80c00acf71cba700482e6f027b03735c56`에서 RMF ON 이동 품질, TF stale 진단, 취소 후 정지 확인을 조사하고 수정했다. 통합 로그에서 adapter의 모든 waypoint `NAVIGATE`가 `mode=''`로 발행됐다. 빈 MoveTo.mode는 FINAL로 해석되므로 각 중간 waypoint에서도 최종 자세 정렬을 반복한다. 프로젝트가 고정한 `repair_rmf` SHA `c388eb398faa7c73dae57dc5ccd96a979b3b572d`와 실제 별도 소스 체크아웃 `564c44079486e7fce3ea0822ba70bdafc59d9628`가 달랐고, 후자는 프로젝트의 `move_mode_enabled` 계약을 포함하지 않는다. 따라서 실제 활성 adapter pin을 확인하지 못했다.

수정은 RMF launch의 mode 전달 기본값을 켜서 waypoint 이동은 TRANSIT, 목적지는 FINAL로 전달하고, TF의 sim-time age와 wall-time 수신 age를 별도 진단에 기록한다. TF freshness 임계치, 정지 확인 게이트, 취소 응답을 정지 증거로 간주하지 않는 정책은 유지한다. 기존 정지 확인은 종료된 MoveTo, 새 TF/Odom, 안정 위치·방향·속도를 요구하며 증거 불충분 시 예약과 transit을 유지한다.

## 측정 및 판정

| 항목 | 판정 | 근거 |
| --- | --- | --- |
| launch mode 계약 / waypoint 회귀 | PASS | 수정 전 targeted 22 PASS / 3 FAIL, 수정 후 26 PASS. 구체 회귀는 빈 mode 기본값, TF 진단 부재, stale stop case setup 오류였다. |
| 전체 회귀 | PASS | `./test.sh`, 347 tests, exit 0, 43.34 s. Run `run_20261216T041727347590Z_jeong_rmf_p0_motion_tf_5d9a9182`. |
| Fake smoke | PASS | `./test.sh --smoke`, 347 tests, T001 WORKING→ASSISTING→SUCCESS, exit 0. Run `run_20261216T042059294403Z_jeong_rmf_p0_motion_tf_3af0c8e1`. |
| stale 예시 | PASS (단위 재현) | sim age 0.567 s는 0.5 s 기준 초과, wall receive age 0.772 s는 1.0 s 기준 이내. 별도 시계 진단과 stale→fresh 복구를 검증했다. 실제 Isaac RTF가 아니다. |
| 실제 Isaac / RMF | BLOCKED | domain 137에서 Isaac/RMF runtime과 설치 adapter 부재, pin mismatch. 실물리, RTF, 실제 속도/이동시간/최소 로봇 간격/협상 로그는 N/A. |

## 원인 검토 및 한계

- RMF graph waypoint, location, Nav2 goal은 동일한 `map` 좌표 x/y/yaw를 사용한다. 추가 좌표변환은 발견하지 못했다. Graph clearance는 `shop_collision.yaml`에 의존한다.
- RMF fleet 속도 상한 0.8 m/s와 Nav2 MPPI 상한 1.4 m/s는 설정 상한 비교이며 실제 속도 측정이 아니다.
- 카메라 optical 방향과 전진축의 물리적 정렬은 검증하지 못했다.
- TRANSIT mode는 중간 waypoint의 terminal alignment를 피하지만 현 action/adapter 계약은 waypoint별 NavigateToPose 호출을 하나의 연속 경로로 합치지 않는다. 연속 경로는 adapter 및 path-level action 계약 변경 후속 사항이다.
- TF stale 판정은 `/clock` 기준 header age 0.5 s와 monotonic wall receive gap 1.0 s를 독립적으로 사용한다. 보고된 0.567/0.772 값은 첫 기준만 넘었고 두 번째는 넘지 않았다. 자동 timeout 증가는 하지 않았다.
- 정지 응답 유실/TF stale에서는 정지 증명 불가로 예약·interlock을 유지하며 신규 이동은 거절된다. fresh stationary TF/Odom 뒤에만 해제된다.

## 재현과 증거

실행은 ROS domain 137, localhost discovery, CPU/Fake에서 수행했다. 별도 DB는 `/tmp/rmf-p0-motion-tf-smoke/repair_fake.db`; domain 142와 사용자 `.rmf_schedule_node.yaml`은 건드리지 않았다.

```bash
./test.sh
./test.sh --smoke
```

각 Run 폴더의 `metadata.json`, `commands.sh`, `logs/stdout-stderr.log`, `resources.csv`, `figures/`에 시간/호스트/환경/원본 로그 및 측정 샘플이 있다. raw 장기 로그나 Isaac 영상은 생성되지 않았다. 실험 인덱스 업데이트는 작업 트리에 남기되 본 변경 커밋에는 포함하지 않는다.

## 병합 판단

**CONDITIONAL — 인간 검토 필요.** CPU/Fake 회귀는 통과했으나 활성 adapter pin을 `c388...`로 맞춘 실제 Isaac RMF ON/OFF 비교가 남아 있다. 위도우 없는 실제 통합 검증과 연속 경로 개선을 후속 조건으로 둔다. 안전 가드 우회, 예약 강제 해제, 위치 강제 변경, teleport는 수행하지 않았다.

# 표준 RMF 두 로봇 검증

기존 Isaac 5.1.0/RTX 2060, Jazzy Domain 169, 공식 Schedule과 Easy Full Control, Adapter `bafe4f9`, 기존 Nav2/Collision Monitor를 사용했다. 관제는 `rmf_transit_mode:=standard`, Adapter는 `allow_concurrent_motion:=true`와 공통 ownership DB 경로를 사용한다. 고급 L2 기준선은 `2205a36`에 보존했다.

- 개별 도착 및 정차 후 해제 2건 통과. 긴 동시 주행은 filtered odom으로 wall 127.930 s를 확인했으며 도착은 시험 제한시간을 넘겼다.
- 짧은 동시 주행은 wall 15.937 s 겹쳤으며, robot1 `charge_C`와 robot2 `charge_D` 모두 도착·정차·해제했다. 속도 기준 0.03 m/s, 유효 최근 표본 0.35 s 이내.
- 경합 1차는 robot1이 공식 Adapter에서 wall 53.609 s 대기 후 재개했다. Notice 없음, robot1 도착 시간 초과.
- 경합 재시도는 실제 Schedule conflict 0의 Notice 및 참가자 0/1의 resolved Conclusion·Ack를 기록했다. Adapter가 교체 활동을 `overlapping_activity`로 취소해 최종 도착은 실패했다. 두 MoveTo가 canceled로 끝났고 Control은 정차 확인 후 예약을 해제했다.

[측정값과 원본 경로](measurements.json). 원본은 `jeong` 호스트의 로컬 저장소이며 로그·DB 접근에 해당 호스트 파일 권한이 필요하다. 등록 검색 지연 시도는 `/tmp/l2-standard-isaac.WSU73G`, 중복 MoveTo 실패는 `/tmp/l2-standard-retry.IZUDAG`에 보존했다. Control 집중 시험 41건과 중복 가드 1건이 통과했다.

기존 호스트 ROS/Isaac 오버레이와 RMF Docker 빌드를 사용한다. 리포지토리 루트에서 아래를 실행하며 `cross.py`는 짧은 동시 주행→경합, `headon.py`는 경합만 실행한다.

```bash
evidence=experiments/issue_026_rmf_backend/l2_standard
run=$(mktemp -d /tmp/l2-standard-reproduce.XXXXXX)
cp -a /tmp/l2-standard-cross.dOLjHU/graph "$run/graph"
cp "$evidence/cross.py" "$run/probe.py"
python3 tools/experiment/record_run.py run --output "$run/runs" --experiment isaac-standard-rmf --issue 026 -- \
  sg docker -c "bash '$PWD/$evidence/live.sh' /tmp/l2-resume-cpu.BRhZIx/output '$run'"
```

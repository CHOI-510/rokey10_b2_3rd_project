# L3-A Fake 2대 실행 (run_20261215_cpu_fake2 방식)

adapter 준비: `mkdir -p <결과>/adapter && git -C ~/repair_rmf_ws/src/repair_rmf archive fddb94b | tar -x -C <결과>/adapter`, 이 폴더의 `inside.sh` · `probe.py` 를 `<결과>/` 에 복사.
- Docker(`repair-rmf:jazzy` 있을 때): `docker run --rm --network none -v <저장소>:/repo:ro -v <결과>:/work --entrypoint bash repair-rmf:jazzy /work/inside.sh`
- 네이티브 ROS(이미지 없을 때): `REPO=<저장소> ADAPTER=<결과>/adapter WORK=<결과> ROS_DOMAIN_ID=87 bash <결과>/inside.sh` (RMF · Nav2 apt 패키지가 깔려 있어야 함)

결과: `<결과>/{on,off}-probe.log` 의 `RESULT` 줄 (on = zone_lanes:=true 시나리오 1·2, off = 비교군 시나리오 1), `*-key.log`, `*.db`.
판정: on s1 `lock_accepted=true` · `robot2_arrived=true` / on s2 `robot1_arrive_s > car_done_s` · waits 에 robot1 lift_1_park_1 / off s1 = #55 동작 (잠금 거절 또는 RMF 이동 보류).

# L3-B Fake 2대 실행 (l3a kit 과 같은 방식)

adapter: `git -C ~/repair_rmf_ws/src/repair_rmf fetch origin feat-26-l3b-dispatch && git -C ~/repair_rmf_ws/src/repair_rmf archive 82793bb | tar -x -C <결과>/adapter`, `inside.sh` · `probe.py` 를 `<결과>/` 에 복사. 실행은 l3a kit README 와 같음 (Docker 또는 `REPO=… ADAPTER=… WORK=… bash inside.sh`, `REPS=10` 반복수).
결과: `rmf_bid-probe.log` `RESULT` (complete · busy_excluded · race ×REPS), `rmf_bid-key.log` 첫 줄 `REFUSED_not_owned=<경쟁 조건 거부 횟수>`, `own-probe.log` (회귀).
판정: complete finished · state SUCCESS / busy_excluded different=true / race 의 REFUSED 수를 report 에 숫자로 / own complete SUCCESS.
혼합 하드웨어: `SUCTION=robot2 PROBE=probe_hw.py MODES=rmf_bid` 를 환경 변수로 주고 `probe_hw.py` 도 함께 복사 (Docker 면 `-e`). 판정: `mixed` 3회 first=robot1 · 두 번째 거절, `mixed_gap` 두 번째가 배정 없이 끝남.

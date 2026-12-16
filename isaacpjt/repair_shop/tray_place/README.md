# 작업자 트레이 스캔 배치 시험 (`tray_place`)

가져오는 과정(선반 → 로봇 트레이)은 생략하고 **작업자 트레이(Tray1/2)에 내려놓는 로직만** 본다. 실제 `arm_link.ArmTask('place tray')` 를 그대로 구동한다
(ROS · HMI · RMF 없음). 로봇을 트레이 앞에 세우고, 로봇 트레이 홈에 공구상자가 실려 있다고 가정한 뒤, 트레이에 장애물을 올려 둔다.

```bash
cd isaacpjt/repair_shop/tray_place
ISAAC=~/isaacsim ./run.sh --out /tmp/tp --scenario mixed --place --gui --hold 5     # GUI · 끝나고 5 s 뒤 종료
ISAAC=~/isaacsim ./run_matrix.sh /tmp/tp_matrix                                      # 헤드리스 9조건 (재현 · 증거)
```

판정은 `OUT/result.json` 의 `verdict` 와 로그 `RESULT:` 줄 (Isaac `python.sh` 는 실패해도 종료코드 0).
PASS = ① 계획한 자리가 장애물과 겹치지 않고 트레이 안 ② 기본 놓을 곳이 막혀 있었음(empty 제외) ③ 실제로 놓은 뒤 장애물이 2 cm 넘게 밀리지 않음
④ 최종 위치가 트레이 위·겹침 없음 ⑤ 전진했다면 원위치 복귀 5 cm 이내.

| 시나리오 | 장애물 (실제 에셋만) |
|---|---|
| `empty` | 없음 |
| `beside` | 공구상자 B 가 기본 놓을 곳을 막음 |
| `boxes` | 박스 S 가 기본 자리를 막고, 박스 L · 공구상자 B 가 주변 |
| `retail` | 엔진오일이 기본 자리를 막고, 전구 상자 · 와셔액 · 공구상자 B 가 주변 |
| `mixed` | 공구상자 B 가 기본 자리를 막고, 박스 L · 엔진오일 · 와셔액 |
| `far` | 로봇 쪽 자리를 박스 S 3개가 막아 먼 자리만 남김 → 들고 앞으로 이동해서 놓기 |

`--base-pose X Y YAW` 로 정차 위치를 바꿀 수 있다(트레이는 기본 놓을 곳이 속한 `Tray1`/`Tray2` 를 자동 선택). `--skip-drift-guard` 는 기존 로봇 트레이 드리프트 가드를 건너뛴다(시험 전용).
`TRAY_SCAN_DEBUG_DIR=DIR` 을 주면 스캔 깊이·점유 격자를 `DIR/tray_scan.npz` 로 저장한다.

시험 하네스가 만드는 가짜 상태(실제 흐름과 다른 점): 로봇 트레이 홈의 공구상자와 그 몸통 파지 자세(`toolbox_tray_pose`)를 이 스크립트가 PR #111 의 위에서 집기 규칙으로 직접 계산해 넣는다.

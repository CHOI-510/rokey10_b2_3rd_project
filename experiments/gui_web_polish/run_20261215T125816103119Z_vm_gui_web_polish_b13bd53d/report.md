# run_20261215T125816103119Z_vm_gui_web_polish_b13bd53d

## 목적과 조건

- 목적 | 지도(RMF lane·닫힌 lane·구역) GUI/웹 + DB·통계 화면 회귀
- 가설 | N/A
- 구성 | ROS 없음, pytest 단위 + GUI 오프스크린(ROS 스텁·데모 SQLite) + 웹 demo/실제 config.json Playwright
- 관련 이슈 | #84
- Git | feat-84-ops-d / 5de59bd926998a5d67b4c0599050c1c8e31bcbd0
- 환경 | vm · Linux-6.18.44-fc-v1782-x86_64-with-glibc2.39

## 실행과 관측

```bash
./test.sh
```

- 시작 / 종료 | 2026-12-15T12:58:16.122033+00:00 / 2026-12-15T12:58:54.347232+00:00
- 명령 종료 결과 | PASS (0)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | 없음

## 해석과 재현

[실행 명령](commands.sh)과 메타데이터의 환경을 사용한다.
명령 종료 결과를 기준으로 표시했다. 검증 기준별 판정, 원인, 미측정 지표,
이전 Run과의 비교는 실행 담당자가 실제 로그와 측정에 근거해 보완한다.

![실측 그래프](figures/measurements.png)

## 지도 · DB 화면 결과 (사람 작성)

- 목적: (1) 관리자 GUI · 작업자 웹 지도에 RMF lane · 닫힌 lane(잠긴 구역) · 구역 · 대피 자리 · 로봇 표시 (2) 관리자 GUI 'DB · 통계' 화면(차트 + 테이블 보기)
- 조건: ROS 없는 VM. pytest + PyQt5 오프스크린(ROS 스텁 · 데모 SQLite 25작업) + 웹 `?demo=1` 과 실제 yaml 로 만든 config.json(지도 포함) Playwright
- 결과: `./test.sh` 304 passed · 3 skipped (+ map_layout 3 · db_query 2). 웹 콘솔 오류 0 (demo · 실제 config 둘 다)
- 확인한 규칙: 닫힌 lane 계산이 rmf_graph.zone_lane_map(실제 RMF lane closure 매핑)과 같음 (test_map_layout), DB 화면은 읽기 전용(쓰기 시 OperationalError) · 테이블 이름 화이트리스트
- 화면(레포 정책상 screenshots/ 는 git 제외 · PR 대화에 첨부): 지도 탭 · 큰 지도 창 · DB 화면 · 웹 지도(demo / 실제 config)
- 재현: `REPAIR_CONFIG_DIR=$PWD/repair_common/config python3 <run>/repro/shot.py out.png` → out_tab_map.png · out_bigmap.png · out_db.png
- 한계(NOT TESTED): 실제 ROS · 실제 운영 DB(~/.ros/repair.db) 크기에서 5초 새로고침 부하 · rosbridge 연결 상태에서 지도 갱신 · 한 방향 lane(그래프 생성기는 아직 양방향만)

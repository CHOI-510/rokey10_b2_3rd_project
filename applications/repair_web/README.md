# repair_web · 작업자 웹

> 기준: main `17dd8f8` (#105 병합). 구현 · 검증 상태는 [로드맵 「지금까지」](../docs/ROADMAP.md#지금까지). [PR #51 통합 상태](../docs/PR51_BASELINE.md) · [실행 매뉴얼](../docs/PR51_RUNBOOK.md)

은정 · PC B에서 정적 HTTP와 rosbridge를 실행한다. 같은 네트워크의 태블릿에서 `http://<PC B IP>:8080`에 접속한다. 브라우저는 WebSocket(기본 9090)으로 `/control/status`를 구독하고 관제 허용 서비스에 요청한다 (작업 · 소환 · 재고 · 비상정지 · 장비 `/equipment/command` · 로봇 직접 명령은 막힘). launch가 공통 YAML(locations · robots · equipment · routes)로 `config.json`을 생성한다.

배치 (오른손잡이 · 왼쪽 보기 · 오른쪽 누르기): **왼쪽** 로봇 상태 · 로봇 소환 · 재고 · 통계·알림 / **가운데** 정비소 맵 · 작업 현황 / **오른쪽** 작업 지시(정비구역 버튼 아래 차량 · 리프트 상태) · 장비.
장비 명령 거절은 확인 팝업, 차량 이동 중에는 상단 노란 접근 금지 띠 (`config.json` 의 `routes` · `locations.zones` 라벨 사용). 정비구역은 공실 · 만실 · 입출고 중, 로봇은 「양보 중」 · 「연결 없음」 표시까지.
지정 로봇 목록은 GUI 와 같이 품목의 장착 조건(`requires` = `hardware`)으로 거른다. `config.json` 을 읽지 못하면 화면은 열리지만 작업 요청을 막는다(`?demo=1` 만 예외). 예전처럼 내장 데모 품목으로 실제 관제에 요청하지 않게 하기 위해서다.
세로 태블릿(900 px 미만)에서는 작업 지시 · 장비가 맨 위. `require_vehicle: true` 면 차가 없는 정비구역 버튼은 꺼진다.

```bash
ros2 launch repair_bringup pc_b.launch.py gui:=false web:=true
ros2 launch repair_bringup fake_all.launch.py gui:=false web:=true
# 관제가 이미 실행 중일 때 웹만 실행
ros2 launch repair_web web.launch.py http_port:=8090 ws_port:=9091
```

ROS 없이 화면만 보려면 레포에서 `cd applications/repair_web/web && python3 -m http.server 8080` 후 `http://localhost:8080/?demo=1`을 연다. demo의 조작은 표시만 하고, fake_all은 실제 관제 서비스를 호출한다. 완료 기준은 두 브라우저에서 상태 갱신과 요청·완료가 관제에 반영되는 것이다.

기본 지도는 공통 설정의 장소와 구역 잠금을 표시한다. RMF 차선과 닫힌 차선 표시는 선택 확장이 지도 데이터를 전달할 때 표시한다. [구성도](../docs/ARCHITECTURE.md#구성도)

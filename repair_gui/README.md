# repair_gui · 관리자 GUI

> 기준: main `17dd8f8` (#105 병합). 구현 · 검증 상태는 [로드맵 「지금까지」](../docs/ROADMAP.md#지금까지). [PR #51 통합 상태](../docs/PR51_BASELINE.md) · [실행 매뉴얼](../docs/PR51_RUNBOOK.md)

은정 · PC B. PyQt5 관리자 화면이다. `/control/status`로 로봇, 정비구역, 장비, 재고, 작업, 이벤트를 표시하고 관제 서비스로 작업 요청·완료·취소, 재고 조정, 소환, 장비 조작(`/equipment/command`) 및 비상정지를 전달한다.

배치 (웹과 같은 원칙 · 왼쪽 보기 · 오른쪽 누르기): **왼쪽** 로봇 상태 · 정비구역 · 장비 상태 · 재고 / **가운데** 작업 현황 · 알림·통계 / **오른쪽** 작업 지시 · 로봇 소환 · 장비 조작.
작업 지시의 지정 로봇 목록은 품목마다 `items.*.requires` = `robots.*.hardware` 인 로봇만 보여 준다 (재고박스 소 · 대는 흡착 robot3 · 4, 나머지 품목은 그리퍼 robot1 · 2). 신규 7종도 품목 목록에 나오며 초기 재고는 0 이다.
장비 버튼은 `equipment.yaml` 에서 자동으로 만들어진다 (차량은 입고 · 출고 대상 선택이 버튼마다 따로).
장비 명령이 거절되면(예: 로봇이 차량 동선에 있음) **경고 팝업**, 차량이 움직이는 동안 상단에 **노란 접근 금지 띠**. 정비구역은 공실 · 만실(대기) · 만실(정비 중) · 입출고 중, 로봇은 액션 서버가 안 보이면 「연결 없음」.

```bash
ros2 launch repair_bringup pc_b.launch.py
# 이미 관제를 실행했으면 GUI만 실행
ros2 run repair_gui worker_gui
# 단일 PC에서 fake 전체 실행
ros2 launch repair_bringup fake_all.launch.py equipment:=true   # 장비 버튼까지
```

글자 · 버튼 크기는 화면 해상도에 맞춰 자동으로 정해지고(1920×1080 에서 본문 18 px) 창은 최대화로 열린다. 더 키우려면 `REPAIR_GUI_SCALE=1.05 ros2 run repair_gui worker_gui` 처럼 배율을 준다. 크기 기준은 `ui_scale.py` 한 곳에 있다.

fake와 real은 같은 관제 상태 메시지를 사용한다. 완료 기준은 요청 수락, 상태·이벤트 갱신, 완료·취소 확인이다. GUI 표시와 조작은 [통합 절차](../docs/MERGE.md)에서 수동 검증한다.

기본 지도는 공통 설정의 장소와 구역 잠금을 표시한다. RMF 차선과 닫힌 차선 표시는 선택 확장이 지도 데이터를 전달할 때 표시한다. [구성도](../docs/ARCHITECTURE.md#구성도)

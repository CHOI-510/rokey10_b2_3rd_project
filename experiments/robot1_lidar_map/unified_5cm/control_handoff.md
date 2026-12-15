# 주행 담당 관제 연동 확인

| 항목 | 확인 결과 |
|---|---|
| 목적지 ID 및 mode | 관제는 장소 ID를 `locations.yaml`에서 조회해 로봇별 `MoveTo` 액션에 `x, y, yaw, mode`를 전달한다. 액션 목표에는 장소 ID 필드가 없다. 직접 관제 호출은 mode를 비워 보내며 서버는 빈 값을 `FINAL`로 처리한다. 지원 값은 `TRANSIT`, `WAIT`, `FINAL`이다. |
| 완료·실패·취소 | MoveTo 서버는 완료 시 `SUCCEEDED / success=true`, 실행 실패 시 `ABORTED / success=false`, 취소 처리 시 `CANCELED / success=false`를 반환한다. 직접 관제 호출은 결과의 `success`를 사용해 성공한 경우에만 현재 장소 ID를 갱신한다. 실패와 취소는 모두 호출 실패로 처리되며, 취소에 별도 관제 반환값은 없다. |
| Nav2·RMF 매핑 | 관제의 `tool_rack`은 `locations.yaml`의 `(2.2, -6.85, -1.570796 rad)`에 매핑된다. MoveTo는 같은 좌표를 Nav2의 `map` 프레임 목표로 전달한다. RMF 라이브 그래프는 같은 장소 ID와 XY를 쓰며, 저장된 검증 기록에 `t_tool_dock → tool_rack` 연결과 `live_allowlist` 등록이 있다. |
| 대표 목적지 | Isaac Sim의 기존 `tool_rack` 주행에서 결과 시점 GT 위치 오차 **6.75cm**, 방향 오차 **2.71°**, 기준 이내 연속 정차 **2.73 sim s**였다. 요청한 10cm·3°·1 sim s 기준을 충족했다. 기존 JSON의 전체 관측 구간 판정은 최대 방향 오차 3.06°로 실패였으며, 위 결과는 연속 정차 구간 기준이다. |
| 팔 접근 거리 | **실측 미측정.** 기존 설정에서 목표의 차체 기준점 XY `(2.20, -6.85)`와 드라이버 배치 XY `(2.60, -8.50)` 사이의 수평 거리 **약 1.70m**는 계산값이다. 차체 기준 전방 1.65m, 횡방향 0.40m이며 TCP 이동 거리나 파지 성능을 나타내는 값은 아니다. |

관제 응답과 목적지 매핑은 소스 및 저장된 RMF 결과로 확인했다. 기존 대표 주행은 MoveTo 직접 호출 시험이며, 관제·RMF 종단 주행과 팔 접근·파지는 이번에 실행하지 않았다.

[기존 GT 주행 결과](route_validation/route_with_inset.json) · [RMF 그래프 검증 기록](rmf_manifest.json)

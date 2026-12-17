# System V2 팔 복원 체크포인트

## 목적과 조건

기준 main `10a1a254146b69212fad155335d7bd20168645eb`, 브랜치 `fix/v2-arm-restore`. 원작성자 공구상자 정면 인식과 파지 기준은 #106 `48dbdea59b`이며 당시 성공은 독립 시험이다. 이번 검증은 호스트 `jeong`, RTX 2060 12 GiB, RAM 31 GiB, Ubuntu 24.04, ROS Jazzy, Isaac Sim 5.1, headless, robot1, Pocket, 작업자 보행 OFF, 단일 Isaac 세션으로 수행했다. A/B 공정은 ROS Detect와 운영 팔 실행기를 사용하는 독립 계획이며 관제와 Nav2 전체 성공을 뜻하지 않는다. 테스트당 표본 1회다.

독립 계획의 스폰은 등록된 충전소 좌표를 USD의 실제 차체 위치라고 가정했다. USD 실제 위치 y=-8.4 m와 설정 충전소 y=-8.0 m의 차이로 스캔 위치에서도 약 0.4 m 오차가 발생했고 `toolbox_approach_outside_scan_envelope`가 발생했다. 수정은 실제 차체의 USD 변환을 기준으로 목적 위치를 계산한다. 수정 직후 첫 관측 차체는 (5.68354, -4.80205) m, 목표는 (5.683466, -4.80) m다. 물리 정착 후에는 차체가 움직일 수 있다. 적용 전 Run `run_20261217T033125143496Z_jeong_v2_live_73f719d2`, 적용 후 A Run `run_20261217T033258453809Z_jeong_v2_live_2c9efc67`이다.

## 결과

| 항목 | A | B |
| --- | --- | --- |
| Run ID 접미부 | `2c9efc67` | `d6209177` |
| 정면 RGB-D와 Detect | PASS, confidence 0.877, mask 924 pixels | PASS, confidence 0.900, mask 929 pixels |
| 접근 완료 오차 | 0.040 m, 0.005 rad | 0.040 m, -0.001 rad |
| 물리 파지와 상승 | PASS, 0.100 m, 기울기 0.1° | PASS, 0.101 m, 기울기 1.3° |
| Pocket 삽입 | PASS, 해제 후 기울기 0.2° | PASS, 해제 후 기울기 0.1° |
| 수납 | 공정 응답 PASS | 공정 응답 PASS |

값은 각 로그의 단일 샘플이며 기울기는 PhysX 시뮬레이션 측정이다. 최종 위치 오차와 접촉력 검증은 N/A. CPU 추론을 사용했다. 스폰 보정 뒤 A/B에서 정면 서비스의 capture timestamp와 base frame 검사, 실제 상공 CV 및 물리 파지, 슬롯 안착 검사와 home 응답까지 수행됐다. domain 141에서 다른 작업공간의 관제 프로세스가 뒤늦게 발견되어 시험 격리는 완전히 확인되지 않았다. 관제 E2E와 두 대 이상은 별도 격리 시험이 필요하다.

독립 원본 경로의 기본 장면 A는 `hook_lift_failed`, `run_20261217T032335862963Z_jeong_toolbox_baseline_a9ccac93`. 현재 장면 정면 인식 단독은 의도된 `front_detected_pick_path_not_validated`, `run_20261217T032503994142Z_jeong_toolbox_baseline_d1c5ee5c`. 원본 웨이포인트 A는 인식·접근·0.101 m 상승 뒤 `slot_down` 및 탐색 시간 초과를 반복해 중단했다, `run_20261217T032550582396Z_jeong_toolbox_baseline_46c7a0ec`. 원본 시험 종료 코드 0이 물리 PASS를 뜻하지 않는다. 이 시험과 운영 실행기의 삽입 구현에는 차이가 있다. 최초 현재 장면 시험의 모델 경로 누락 실패도 보존했다.

격리 V2 빌드 12개 패키지 PASS `run_20261217T032525102234Z_jeong_v2_build_cea873ee`. 수정 후 `./test.sh` 282개 PASS `run_20261217T033555409918Z_jeong_regression_1f606e8c`. 수정 전 관련 CPU 시험 22개 PASS `run_20261217T032624662823Z_jeong_v2_contracts_41e57180`. `git diff --check` PASS.

관제 시험은 141에 기존 다른 관제 프로세스가 발견돼 종료하고 217로 재시작했다. `run_20261217T033919667689Z_jeong_system_v2_4e13075c`에서 robot1 READY 및 T001 A 공급 요청·Nav2 이동을 확인했다. 사용자의 중단 지시에 따라 T001 취소 및 비상정지 후 CANCELED, 재고 A/B 각각 4개를 확인하고 시험 프로세스를 종료했다. 시스템 전체 공급, 작업대 배치 및 복귀는 NOT TESTED다. 141의 기존 프로세스는 건드리지 않았다.

## 재현

아래는 단독 공정이다. 같은 도메인에 다른 ROS 노드가 없는지 확인하고 실행한다. 각 실행은 별도 Isaac 세션이어야 한다. 위 Run의 정확한 실행 명령과 설정 스냅샷은 각 폴더 `commands.sh`, `config/`, `metadata.json`에 있다. 일반 테스트의 Recorder `status`는 프로세스 종료 코드 기준이다. 물리 판정은 로그의 단계 결과와 최종 응답을 함께 읽는다.

```bash
./run.sh build --parallel-workers 2
cat > /tmp/v2_arm_restore_live_pick.yaml <<'PLAN'
start_at: toolbox_scan
stages:
  - skill: front_scan
  - skill: front_recognize
    item: toolbox_A
  - skill: toolbox_approach
    item: toolbox_A
PLAN
ISAAC_DIR="$HOME/isaacsim-5.1.0" \
REPAIR_TOOLBOX_WEIGHTS="$HOME/toolbox_AB_seg_v2_best.pt" \
REPAIR_RETAIL_WEIGHTS="$HOME/retail_3cls_seg_v2_best.pt" \
PYTHONPATH="$HOME/pr51_vision_venv/lib/python3.12/site-packages" \
./run.sh standalone --plan /tmp/v2_arm_restore_live_pick.yaml --tray-profile pocket --domain 217 --headless --live
```

B는 YAML의 두 `toolbox_A`를 `toolbox_B`로 바꾼 뒤 별도 세션에서 실행한다. toolbox 모델 SHA-256은 `bf9998e6c3372f0718da0ebaad2f42c4ed2d2fde162524b5919d0e597271146c`, retail 모델은 `2740fca4368619ff9df7c4cc797ef374cfa8b7f94d08b5a39a3c86d2f5d804b5`다. 모델 파일은 이 호스트의 HOME에 있고 공유 저장소가 아니다.

## 다중 물체 통합 계약과 재개 지점

현재 `ToolboxPick`은 품목명으로 `cfg['items']`의 `prim_by_robot` 또는 `prim` 하나를 선택하고, `toolbox_table_items[item]['xy']`와 검출점을 비교한다. 접촉 감시, rigid body 경로, 슬롯 적재 상태도 그 선택된 prim에 연결된다. 동일 품목의 실제 4개 인스턴스 중 검출한 객체를 식별해 전달하는 계약은 아직 없다. Detect 품목명과 Pose만으로는 같은 품목 여러 개의 prim을 고유 식별할 수 없다.

두 공구정리대와 A/B 총 8개 통합 시 공통 레지스트리에서 각 물리 인스턴스의 고유 ID, 품목, 위치·예약 단위, USD prim 및 rigid body를 제공해야 한다. 관제의 재고 차감·예약, 검출 결과, 선택 대상, 접근·접촉 검증과 적재·배치 완료가 같은 ID를 유지해야 하며 다른 인스턴스를 품목명만으로 대체해서는 안 된다. 선행 변경과 인터페이스 형식은 다른 담당자의 배치 구현을 확인한 뒤 결정한다. 이 체크포인트는 계약 요구를 기록하며 다중 인스턴스 구현을 주장하지 않는다.

다음 작업은 격리 도메인과 새 DB에서 A/B 관제 공급 전체, 작업대 재파지·배치·수납·복귀 및 GUI/Web/DB를 검증하는 것이다. 이후 robot3 흡착, 회수, 소모품, 협동 범퍼와 주행 통합을 검증한다. #113 원본과 V2 anticipatory 프로파일 차이는 `NAVIGATION_HANDOFF.md`에 있다. 미검증 기능의 capability는 활성화하지 않았다. 주행의 전체 대조 및 실제 물리 재검증은 NOT TESTED다.

원시 로그·영상·DB는 이 호스트 `/tmp/v2_arm_restore_experiments` 약 33 MiB, `/tmp/v2_arm_restore_toolbox_A_waypoint` 약 2.3 MiB, `/tmp/v2_arm_restore_system_217.db` 약 96 KiB에 있다. 로컬 파일이며 외부 공유 위치가 아니다. 해당 호스트에서 읽을 수 있고 `/tmp` 정리 시 사라질 수 있다. recorder의 일부 생성 보고서는 종료 코드만으로 PASS를 표시하므로 위 실제 결과를 우선한다.

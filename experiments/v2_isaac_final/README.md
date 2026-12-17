# V2 통합 검증

기준 커밋 `822917c`는 #128 `5030d31`과 #129 `ab71063`를 합쳤다. 확인한 `origin/main`은 `10a1a25`였으며 통합 브랜치에 이미 포함됐다. #129의 스폰 보정은 독립 실행에만 적용된다. 공통 장면에서 A/B 각 4개가 생성됐고 두 정리대의 슬롯 지정과 예약은 슬롯 프로필에서 사용한다.

## 비교 결과

| 시험 | 결과 | Run ID 또는 증거 |
| --- | --- | --- |
| Jazzy 격리 ROS 빌드 | PASS, 12개 패키지 | `run_20261217T040037372163Z_jeong_build_d5be78ae` |
| `./test.sh` | PASS, 286개 | `run_20261217T040041756406Z_jeong_regression_743ba8a9` |
| `python3 tools/layout/check_shop.py` | PASS, 두 PGM의 장면 대비 차이 0칸 | `run_20261217T040115115317Z_jeong_layout_074a56b1` |
| `python3 tools/layout/check_toolbox_slots.py` | PASS, 충돌 형상을 가진 동적 prim 8개 | `run_20261217T040115115268Z_jeong_slots_0cb2d467` |
| robot1 정면 스캔·접근·파지·Pocket 적재·수납 | PASS, Isaac 5.1 / RTX 2060 | `run_20261217T040124330935Z_jeong_robot1_toolbox_716a96f6` |
| robot1 적재 후 `lift_1_tray` 주행 | FAIL, Collision Monitor 발동 후 Nav2 진행 실패 | 동일 실행, `nav_trace.csv`, `scan_trace.csv`, `arm-stopped.yaml`, `final-status.txt` |

물리 재현은 기존 체크포인트와 같은 직접 접근 프로필로 진행했다. 통합 공통 장면, robot1, Fast DDS 도메인 218, 신규 DB, 작업자 보행 OFF 조건이다. 대조 실행에서 A 검출 신뢰도 0.888, 마스크 1231 px, 근접 오차 0.040 m·0.001 rad, PhysX 상승 0.101 m, Pocket 해제 후 기울기 0.2°를 기록했다.

`lift_1_tray` 이동 시작 약 6.7초 뒤 Stop 폴리곤이 연속 발동했다. 이후 28초 구간(호스트 시계, 0.5초 간격)에서 수집한 원본 속도 및 smoother 명령 56개가 모두 0 이외 값을 가졌다. 같은 구간에서 수신한 monitor 출력과 최종 `cmd_vel`은 각각 5개였고 모두 0이었다. Odometry 최대 변위는 약 0.019 m였다. 한 시점의 local costmap은 해상도 0.05 m, 120×120칸, 점유 100 칸 수 0이었다. 따라서 정지 출력이 우선 원인이다. 고정 정지 표본에서 차체 좌표의 반사점 18개가 Stop 폴리곤 안에 있었으며, 팔은 `stowed=true`, 적재는 `tray`였다. 해당 좌표는 Pocket 근처와 겹쳤다. 기존 기록과 이번 시험의 센서 반사체 식별자는 N/A다.

초기 실행은 상속된 다른 워크스페이스의 overlay 때문에 종료 코드 2로 차단됐다. 격리 빌드에서 해결했다. 검사기의 일반 Python과 Isaac 내장 Python에서 `pxr` 가져오기가 실패했으며, 임시 venv에 `usd-core`를 설치해 두 검사를 통과했다. 실패 실행도 같은 로컬 기록에 보존했다.

## 재현과 증거

```bash
./run.sh build
./test.sh
python3 tools/layout/check_shop.py
python3 tools/layout/check_toolbox_slots.py
```

Isaac 기동과 요청은 통합 Draft PR의 실행 명령을 사용한다. 과거 물리 대조는 `--toolbox-direct-approach`를 사용했고, 슬롯 운영 시험은 `--toolbox-slots`를 사용한다. 두 옵션은 상호 배타다.

원시 기록은 호스트 `jeong`의 `/tmp/v2-final.vpb3VR`이다. 해당 PC에서 `runs/<시험>/<Run ID>`로 접근한다. 호스트별 실제 시연에서 물리 센서·프레임 처리 성능 및 화면 캡처는 N/A다.

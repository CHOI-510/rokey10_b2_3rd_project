# 이관 맵

기준 소스는 `d8e6d561e1732dd81bb092795f41484d3201cc11`이다.

| 기존 루트 패키지 | 신규 상위 디렉터리 |
|---|---|
| repair_control, repair_database | operations |
| repair_manipulator, repair_navigation, repair_vision | robotics |
| repair_equipment | facility |
| repair_gui, repair_web | applications |
| repair_openrmf | extensions |

모든 ROS 패키지 이름은 기존 이름을 사용한다. 별도 cherry-pick은 없다.

| 기존 파일 또는 책임 | 신규 경로 |
|---|---|
| Isaac 및 시설 USD 원본 | `isaacpjt/assets/` · 개별 경로와 원본 SHA는 ASSET_MANIFEST 참조 |
| Isaac 통합 앱·World·물리 스텝 | `isaacpjt/simulation/core/` · 기존 진입점이 호출 |
| Isaac 로봇 설정 | `repair_common/config/robots/robot_instances.yaml`과 기존 로봇·장소 YAML |
| 통합 팔 실행기 | `isaacpjt/bridges/manipulator_bridge.py` · 기존 ArmTask/ToolboxPick 호출 |
| Detect와 모델 라우팅 | `robotics/repair_vision/repair_vision/manipulation/`, `core/` · 기존 Python import 유지 |
| Toolbox 공급 관측·접근 | `operations/repair_control/repair_control/scenarios/toolbox_supply.py` |
| ROS 독립 요청과 실행 전 검사 | `run.sh`, `setup.sh`, `tools/system_v2/` |

#111의 정리대 장면, 사선 스캔과 반환 시험은 검토했다. 기준선의 #110 TF 경로에 그대로 적용할 수 있는 검증된 운영 변경을 확인하지 못했다. 로컬 WIP `ac5b82a`는 스패너·드릴 2대 시험이며 작업자 트레이 하역과 통합 물리 진행 근거가 부족하다.

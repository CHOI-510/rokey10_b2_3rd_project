# System V2 체크포인트

- Phase 0 기준 main: `d8e6d561e1732dd81bb092795f41484d3201cc11`.
- 별도 worktree의 기존 `refactor/system-v2`는 기준 SHA와 동일해 재사용했다.
- #106 (`9711f7c`), #109 (`285a991`), #110 (`d8e6d56`)은 기준선에 포함된다.
- 열린 #111 (`127f79901c644e5ecd7ef60f6cf03fa0664aec89`)은 반환 시험과 장면 위치 변경을 함께 담고 있다. 통합 반환과 장면·지도 일치 근거를 확보할 때까지 운영에 이관하지 않는다.
- 다음 작업은 ROS 패키지 소스 경로 이동이다.

- Phase 1 ROS 소스 경로를 도메인으로 이동하고 패키지명과 설치 엔트리 포인트를 유지했다.
- 다음 작업은 장면과 관련 에셋의 단일 경로 적용이다.

- Phase 2 에셋을 `isaacpjt/assets`로 이전했다. ROS와 Isaac에 동일 YAML 카탈로그를 적용했다. CPU 회귀는 264건 통과했다. 레이아웃 및 시뮬레이션 재검증은 VALIDATION에 누적한다.

- Phase 3 통합 실행의 앱, World 생성, 물리 시간, 루프와 로봇 컨텍스트를 분리했다. 구문 검사 PASS. 기존 독립 물리 시험의 전환과 Isaac 실행은 미검증이다.

- Phase 4 통합 팔 실행기와 toolbox 작업 디스패치를 Isaac 브리지로 추출했다. 기존 홈, 취소, 협동 제어와 PickPlace 호출 규격을 보존했다. 관측 제어권과 품목별 전체 스킬 전환은 남아 있다.

- Phase 5 조작 Detect를 역할별 패키지로 옮겼다. 새 캡처는 요청 이후의 동기 RGB-D와 촬영 시점 TF를 요구한다. 주행·CCTV 인식 모델은 MODEL MISSING이다.

- Phase 6 Toolbox 공급 관측·접근 흐름을 시나리오 모듈로 추출했다. 예약 위치와 기존 ROS 인터페이스를 보존했다. 기존 회수·충전·협동 경로는 검증 대상이며 세부 분리는 남아 있다.

- Phase 7 실행 CLI, 격리 colcon 빌드와 소스·USD 검사 추가. 로컬 기본 장면의 의존성 검사 PASS. Standalone 정면 스캔은 통합 Detect 서비스로 요청하며 파지 단독 실험은 CLI에서 제외했다.

- Phase 8 기본 빌드, CPU, Fake Smoke, 로컬 장면·지도와 4대 USD 합성 PASS. 선택 Open-RMF의 기존 후보 그래프 실패 5건 재현. 기술 결과와 제한은 VALIDATION 참조.
- 주요 구현 커밋은 Phase 0 `fe97565`, 1 `2ae5b10`, 2 `ca1af04`, 3 `49d8e0d`, 4 `511c2af`, 5 `7ef4971`, 6 `474b2fc`, 7 `ef2a028`. Phase 8에서 검증에 따라 스폰 단일화 및 임시 USD 합성 검사까지 보완했다.
- Draft 검토 후 물리·배포 실증, 관측 제어권 통합과 세부 스킬 이관이 남아 있다.

- PR #112 후속 · `e2c4e63`, `7a7581d`. 홈 트레이 선택, 공통 팔 모델, 관측 소유권, 분리 실행 단계, 역할별 비전 진단과 선제 회피 프로파일을 연결했다. 기존 PR을 유지한다. 항목별 상태는 ARCHITECTURE의 완료표, 실측·잔여 검증은 VALIDATION을 참조한다.

- 운영 안정화 후속 · Runtime Preflight 및 실제 Stow ACK 기반 배정, pocket 공구 공급 플랜, 단계별 팔 실행과 Live Detect, 슬롯 기준 재파지를 연결했다. 시연은 reservations + Nav2 고정이다. 연구 확장 관련 추가 조사·수정·검증은 종료했다.
- 완료 확인: Jazzy 빌드 11개, 변경 계약 48건, 소스·USD Preflight PASS. 앞선 후속의 CPU 269건과 Fake 공급·회수·복귀 PASS. 실제 Runtime READY, GPU 물리, 적재 포함 안전 범위는 NOT TESTED.
- 미완료: 범퍼 개별 Standalone, 타입별 Recovery, 전구 파지, 작업대 정밀 회수, 독립 적재/재파지용 검증 상태 Fixture, #111 반환 물리 이관. SCENARIO_MATRIX, SKILL_CATALOG, TEAM_HANDOFF, GPU_ACCEPTANCE 참조.

# 시뮬레이션 Stop 후 처음부터 다시 실행

## 3대 PC 자동 초기화

일반 `system --layout three` 실행은 Stop → Play 자동 초기화가 기본 활성화된다. 세 PC에서 같은 커밋, 로봇 목록, ROS 도메인과 활성화 관련 옵션을 사용한다. 전용 임시 DB를 사용하므로 실운용 DB나 연결된 실물 장비와 함께 실행하지 않는다.

```bash
# 비전 PC
./run.sh system --layout three --host gpu_b --robots 1 --domain 141
# 관제 노트북
./run.sh system --layout three --host ops --robots 1 --domain 141
# GPU A: Isaac 및 로봇 실행부
./run.sh system --layout three --host gpu_a --robots 1 --domain 141
```

Isaac에서 처음 Play를 누르고 관제의 Ready를 확인한다. Pause → Play는 상태를 유지하고 Stop → Play는 DB를 백업하고 초기 재고를 복원한 뒤 세션을 재시작한다. GUI/Web 재연결과 Ready 게이트 및 이전 세션 격리는 기존 자동 초기화 경로를 따른다. 자동 초기화를 끄려면 **세 명령 모두** `--no-demo-timeline-reset`을 추가한다. `--demo` 및 `--demo-timeline-reset` 명시 옵션은 유지된다. fake, headless, 사용자 지정 DB 또는 `--apply-demo-inventory`는 기본 자동 활성화 대상이 아니다. 세 PC에 동일한 정책을 적용해야 하므로 이런 옵션으로 자동 초기화를 사용하지 않을 때도 세 명령 모두 `--no-demo-timeline-reset`을 지정한다. 다른 배치와 standalone의 기존 기본 동작도 유지된다.

자동 초기화의 실제 멀티 PC 실행은 **NOT TESTED**다. 아래는 별도 실행부 등을 위한 수동 콜드 재시작 절차다.

## 첫 실행 전

모든 PC에서 같은 커밋, ROS_DOMAIN_ID, robots 목록과 설정을 사용한다. 각 터미널에서 `docs/SETUP.md`에 맞춰 환경을 준비한다. 관제에는 전용 DB를 지정한다. 예를 들어 `pc_b` 또는 `up.launch.py`의 인자로 `db_path:=/tmp/repair_sim_demo.db`를 준다. 여러 PC라면 DB 파일과 아래 초기화 명령은 **관제 PC**에 있다. RMF를 쓴다면 원장 DB도 같은 파일로 설정해야 이 절차가 함께 비운다. 별도 파일은 자동 초기화되지 않는다.

## 작업 중단과 복원

1. 새 작업 요청을 중단하고 Isaac 창에서 **Stop**을 누른다. Isaac 창을 닫고 해당 `run_isaac.sh`가 종료될 때까지 기다린다. Stop만으로는 Python 실행 상태가 새로 만들어지지 않는다.
2. 모든 PC에서 사용 중인 `up.launch.py`, `pc_a`, `pc_b`, `pc_c`, Nav2, 비전 및 RMF 실행 터미널을 Ctrl+C로 종료하고 종료 완료를 확인한다. 별도 실행한 노드도 종료한다. 다른 실험이나 다른 사용자의 프로세스를 임의 종료하지 않는다.
3. 관제 PC에서 실제 사용한 시뮬레이션 DB 경로를 확인한 뒤 아래 명령을 실행한다. `--all-processes-stopped`는 자동 검사가 아니라 실행자가 모든 쓰기 프로세스를 종료했다는 확인이다. 매 실행마다 존재하지 않는 새 백업 파일을 지정한다. SQLite 백업은 WAL의 내용을 포함한다.

   ```bash
   cd <저장소_경로>
   python3 tools/simulation/reset_database.py \
     --db /tmp/repair_sim_demo.db \
     --backup /tmp/repair_sim_demo_before_reset_01.db \
     --all-processes-stopped
   ```

   기존 백업은 덮어쓰지 않는다. 명령 실패 시 재시작하지 말고 오류와 백업 파일을 확인한다. 필요한 경우 DB 복원은 모든 프로세스를 종료한 상태에서 백업을 사용한다. 작업·장비·이벤트·세션·대기·예약 기록 및 같은 DB의 RMF 원장을 지우고 `inventory.yaml` 기본 재고를 다시 넣는다. 관제의 `apply_demo_inventory` 설정을 켰다면 관제 시작 후 재고는 해당 데모 설정을 따른다.
4. `docs/SETUP.md`의 기존 실행 순서대로 동일한 인자로 다시 켠다. 예를 들어 단일 PC에서 Isaac을 별도 실행하면 새 터미널에서 `isaacpjt/repair_shop/run_isaac.sh`를 실행하고 창에서 Play를 누른 뒤, 각각 `pc_a`, `pc_c`, `pc_b`를 이전과 동일한 인자로 시작한다. `pc_b`에는 위와 같은 `db_path`를 지정한다. `up.launch.py` 통합 실행을 사용하는 경우 같은 layout/host 인자로 재시작하고 `wait_ready`가 통과하는지 확인한다. Isaac 터미널에서는 ROS 환경을 source하지 않는다.
5. 작업을 보내기 전에 `/clock`이 진행되고, 활성 로봇별 scan·TF·주행/팔 연결이 정상이며 관제 화면의 로봇·장비가 준비 상태인지 확인한다. 관제의 작업·예약·이벤트와 재고가 예상 초기값인지 확인한다. 준비 실패 시 명령을 보내지 않는다. `/control/status`는 `ros2 topic echo /control/status --once`로 확인할 수 있다.
6. 동일 작업을 같은 조건에서 다시 요청한다. 두 실행의 시작 위치, 초기 재고, 작업 결과와 실행 시간(시뮬레이션 시간/벽 시간 구분)을 기록한다. 차량·리프트·로봇·물체가 초기 위치인지 시각적으로 확인하고 화면을 보존한다.

## 현재 검증 범위

오프라인 DB 백업과 초기화는 임시 SQLite 테스트로 확인했다. Isaac/ROS 전체를 실제로 두 번 재시작하여 로봇·에셋·동일 작업의 재현성을 확인한 결과는 **NOT TESTED**다. 물리 초기화는 Isaac 프로세스를 완전히 닫고 새로 열 때의 기존 장면 구성에 의존한다. 실제 시연 전에 위 절차를 전 구간 실행해 검증한다.

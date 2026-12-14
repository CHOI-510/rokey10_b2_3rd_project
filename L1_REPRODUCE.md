# Common 기반 RMF L1 재현

지원 도메인은 Jazzy Fast DDS, LOCALHOST, 전용 비기본 도메인이다. 외부 `repair_rmf`를 받을 독립 클론과 함께 실행한다. 빌드는 [Common 정책](repair_common/config/rmf_policy.yaml)의 커밋만 추출한다. 실행기는 adapter 코드 해시와 [ROS 패키지 잠금](repair_common/config/rmf_dependencies.yaml)을 검사한다. CPU 이미지 ID도 이 잠금 파일에 기록했다.

## 빌드 및 CPU Fake

```bash
out=$(mktemp -d /tmp/repair-l1.XXXXXXXX)
git clone https://github.com/CHOI-510/repair_rmf.git "$out/repair_rmf"
bash tools/l1/build.sh "$out/repair_rmf" "$out/build"
source "$out/build/install/setup.bash"
bash tools/l1/verify.sh "$out/build/install" "$out/fake"
```

ROS/RMF가 호스트에 없는 경우, 잠금 파일과 일치하는 CPU 이미지를 사용한다. 작업트리와 독립 adapter 클론은 읽기 전용으로, 위 출력 폴더는 쓰기 가능하게 mount한다.

```bash
docker run --rm --network none --user "$(id -u):$(id -g)" -e HOME=/tmp \
  -v "$PWD:/coop:ro" -v "$out:/out" --entrypoint bash repair-rmf:jazzy -c '
    bash /coop/tools/l1/build.sh /out/repair_rmf /out/build &&
    bash /coop/tools/l1/verify.sh /out/build/install /out/fake'
```

`verify.sh`는 새 출력 폴더에서 중복 기동을 시도해 차단 여부를 확인하고, 실제 RMF Schedule/Adapter와 Fake MoveTo에서 모든 Common 목적지를 소환한다. 별도 이동 중 E-stop과 해제 후 복귀도 확인한다. 시뮬레이션 엔진과 GPU가 필요하지 않다.

## 실행 및 종료

```bash
source "$out/build/install/setup.bash"
bash tools/l1/run.sh --run "$out/session" --db "$out/control.db" --domain 174 --profile fake
# 다른 터미널
bash tools/l1/stop.sh "$out/session"
```

런처가 Common 파일 사본과 graph manifest를 생성한다. DDS 중복을 확인한 뒤 Nav2/Fake·Schedule·relay·adapter를 띄우고, MoveTo와 pose의 freshness 및 commission을 확인한 후에 관제를 기동한다. live profile은 새 외부 시뮬레이션/현장 clock과 네임스페이스 TF·odom이 준비되어야 하며, 아래 인계 상태의 현장 제한을 적용한다. `--gui` 및 `--web`은 기존 실행 경로를 호출한다. 정지 시 관제 E-stop과 Action 비활성 상태를 제한 시간 동안 확인하고 소유 그룹만 종료한다. `stop_observed=False`이면 정지 관찰이 성립하지 않은 경우다.

기동 중인 Isaac/Nav2를 재사용할 때는 동일한 DDS 도메인과 현재 Common·Nav2 설정을 사용한다. RMF 실행 환경에는 Jazzy `nav2_msgs`가 필요하다.

```bash
bash tools/l1/run.sh --run "$out/live" --db "$out/live.db" --domain 141 --profile live --external-nav
```

`--external-nav`는 외부 MoveTo 한 개를 재사용한다. RMF 소환 중 E-stop을 걸면 해당 소환을 취소한다. 해제 후 이동하려면 Control에서 새 소환을 요청한다.

## Graph 재생성

```bash
PYTHONPATH=repair_common python3 -m repair_common.rmf_graph \
  --common repair_common/config --map repair_navigation/maps/shop.yaml \
  --nav repair_navigation/params/nav2_params.yaml --out "$out/graph" --plot
```

[정비소 그래프](docs/l1/shop-l1-graph.png)의 청록색은 원형 여유를 검증한 lane, 주황 점선은 CPU 후보 lane이다. PC A의 Nav2/지도 설정과 Common 좌표 원본을 그대로 사용한다. [통합 보고서](L1_INTEGRATION_REPORT.md)의 현장 미검증 항목을 확인한다.

## 집 데스크탑 Headless 검증

Linux x86-64, Ubuntu 24.04 / ROS 2 Jazzy, Docker Engine과 Isaac Sim Jazzy bridge를 사용한다. 아래 예시의 설치 경로와 DDS 도메인은 데스크탑에 맞춘다. Git 저장소 외부의 run 폴더에 원본 로그와 DB가 생성된다. GPU가 승인된 환경에서만 Isaac/Nav2 기동 및 최종 프로브를 실행한다.

| 항목 | 데스크탑에서 지정할 값 |
|---|---|
| 후보 코드 | 이 PR의 `feat-26-rmf-level1` 브랜치의 검토 대상 SHA |
| 외부 Adapter | 독립 Git 클론. 빌드와 loopback DDS 설정 모두 `3a42bcb1bfff41bf010a858bbf95ed783ca17262` 사용 |
| Isaac Sim | `ISAAC_DIR` 기본값 `$HOME/isaacsim`. 설치가 다른 경우 수정. 장면은 후보 checkout의 `isaacpjt/repair_shop/assets/environment_setting_robot1_nav_05.usd` |
| ROS / Nav2 | 호스트 Jazzy Nav2 의존성 및 `nav2_msgs`·`geographic_msgs` 필요. `L1_ROS_PREFIX` 기본값 `/opt/ros/jazzy`, 호스트와 RMF 이미지의 아키텍처 및 Python 3.12 ABI 일치 필요 |
| RMF 이미지 | `L1_RMF_IMAGE` 기본값 `repair-rmf:jazzy`. RTX 2060 로컬 시험에 사용한 ID는 `sha256:9b04c567fa221b3a5dfd47ab6f1549deda221c00cf5be224f008c1ad28ed1d51`. `rmf_dependencies.yaml`의 패키지 버전 검사 적용 |
| DDS / 포트 | `ROS_DOMAIN_ID=141`은 예시 전용 도메인. Isaac, Nav2, 프로브가 동일한 빈 도메인에서 Fast DDS/LOCALHOST를 사용하고 호스트 loopback의 7878을 비워 둔다. Live 컨테이너와 종료 후 확인 컨테이너는 호스트 네트워크와 IPC를 공유한다. |

검증된 RMF 이미지를 옮길 때 IsaacSim16에서 `docker image save -o repair-rmf-jazzy.tar repair-rmf:jazzy`로 내보내고, 데스크탑에서 `docker image load -i repair-rmf-jazzy.tar`로 가져온다. 이미지 아카이브는 Git 외부에 둔다. 이미지가 없다면 고정 Adapter의 `docker/Dockerfile`로 빌드할 수 있다. APT에서 받아온 버전이 잠금과 다르면 런처가 중단하므로 이 경우 검증된 이미지 또는 같은 잠금 버전의 이미지를 확보한다.

### 준비 및 기동

후보 checkout 루트에서 아래를 실행한다. 이미 동일한 후보로 빌드한 호스트 Nav2 오버레이가 있으면 `l1_host_build`를 해당 경로로 지정하고 빌드를 생략할 수 있다.

```bash
export L1_REPO="$PWD"
export L1_ADAPTER="$HOME/repair_rmf"
export L1_RUNS="$HOME/rmf-l1-runs"
export L1_ROS_PREFIX=/opt/ros/jazzy
export ISAAC_DIR="$HOME/isaacsim"
export ROS_DOMAIN_ID=141 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
l1_pin=3a42bcb1bfff41bf010a858bbf95ed783ca17262
# 독립 클론이 없을 때 한 번 실행
git clone https://github.com/CHOI-510/repair_rmf.git "$L1_ADAPTER"
mkdir -p "$L1_RUNS"
export l1_host_build="$(mktemp -d "$L1_RUNS/pc-a.XXXXXXXX")"
git -C "$L1_ADAPTER" show "$l1_pin:config/fastdds_loopback.xml" > "$l1_host_build/fastdds.xml"
source "$L1_ROS_PREFIX/setup.bash"
colcon --log-base "$l1_host_build/log" build --base-paths "$L1_REPO" \
  --build-base "$l1_host_build/build" --install-base "$l1_host_build/install" \
  --packages-up-to repair_bringup
```

동일한 환경 변수를 사용하는 각각의 터미널에서 시작한다. Isaac에서 robot1이 준비된 뒤 Nav2를 시작한다.

```bash
# 터미널 A · 전용 Isaac Sim
ISAAC_LOG_PATH="$l1_host_build/isaac.log" \
  "$L1_REPO/isaacpjt/repair_shop/run_isaac.sh" --headless --robots robot1 --physics-lidar --play-on-start
```

```bash
# 터미널 B · 전용 Nav2
source "$L1_ROS_PREFIX/setup.bash"
source "$l1_host_build/install/setup.bash"
export REPAIR_CONFIG_DIR="$L1_REPO/repair_common/config"
export FASTRTPS_DEFAULT_PROFILES_FILE="$l1_host_build/fastdds.xml"
export ROS_HOME="$l1_host_build/ros-home" ROS_LOG_DIR="$l1_host_build/ros"
ros2 launch repair_bringup pc_a.launch.py robots:=robot1 fake_manip:=true
```

Nav2의 lifecycle 노드가 활성화되고 robot1이 Common `charge_A`에서 정차한 상태로 후보 checkout 루트에서 실행한다. 정지 중 AMCL이 초기 자세를 아직 발행하지 않았으면 동일한 DDS 환경에서 `/robot1/request_nomotion_update`를 호출해 실제 LiDAR 기반 자세 갱신을 요청한다.

```bash
bash tools/l1/gpu-final.sh "$L1_ADAPTER" "$ROS_DOMAIN_ID" "$L1_RUNS"
```

통과 기준은 충돌 정지 활성 및 LiDAR 관측, 단일 MoveTo/Nav2와 RMF 준비, `charge_B` 이동 중 취소·정차·예약 해제, E-stop 해제 후 자동 재주행 없음, 새 소환으로 `charge_A` 복귀, `stop_observed=True`, 외부 Nav2/MoveTo Action 유지다. 스크립트는 자기 RMF 컨테이너만 정리한다. 작업이 끝나면 검증자가 구동 중인 goal이 없고 로봇이 정차한 것을 확인한 뒤 자신이 띄운 Nav2와 Isaac을 종료하고 각각의 종료 로그를 보관한다. `probe.jsonl`, `supervisor.log`, `preflight-sensors.log`, `external-actions.log`와 Isaac·Nav2 종료 로그를 판정 근거로 사용한다.

[CPU/Fake 및 이전 GPU 증거](experiments/issue_026_rmf_backend/run_20261214_l1_merge_candidate/report.md)

## 공용노트북 Isaac GUI 재현 · 12/18 보존본

공용노트북의 Linux 데스크톱 세션에서 실행한다. PR #28의 깨끗한 checkout, Isaac Sim 5.1.0 설치 절대경로, 호스트 ROS Jazzy와 Nav2 오버레이, Docker `repair-rmf:jazzy`, 고정 Adapter가 필요하다. 위 **준비 및 기동**의 빌드 블록을 후보 checkout에서 실행하되 `ISAAC_DIR`, `L1_ADAPTER`, `L1_RUNS`를 공용노트북의 실제 경로로 지정한다. `141`은 사용이 예약된 빈 도메인일 때만 사용하고 다른 경우 모든 터미널에 같은 예약 도메인을 지정한다. 다른 Isaac/Kit 실행이 종료되어 있고 TCP 7878, 18080, 19090이 비어 있어야 한다.

빌드한 터미널에서 공통 환경을 저장한다. 출력된 환경 파일 절대경로를 이후 각 터미널의 `L1_ENV`로 사용한다.

```bash
test -x "$ISAAC_DIR/python.sh"
test -d "$ISAAC_DIR/exts/isaacsim.ros2.bridge/jazzy/lib"
docker image inspect repair-rmf:jazzy --format '{{.Id}} {{.Architecture}}'
unset ROS_STATIC_PEERS ROS_LOCALHOST_ONLY
export FASTRTPS_DEFAULT_PROFILES_FILE="$l1_host_build/fastdds.xml"
export REPAIR_CONFIG_DIR="$L1_REPO/repair_common/config"
export ROS_HOME="$l1_host_build/ros-home" ROS_LOG_DIR="$l1_host_build/ros"
ros2 node list --no-daemon
ss -H -ltn '( sport = :7878 or sport = :18080 or sport = :19090 )'
declare -px L1_REPO L1_ADAPTER L1_RUNS L1_ROS_PREFIX ISAAC_DIR l1_host_build \
  ROS_DOMAIN_ID ROS_AUTOMATIC_DISCOVERY_RANGE RMW_IMPLEMENTATION FASTRTPS_DEFAULT_PROFILES_FILE \
  REPAIR_CONFIG_DIR ROS_HOME ROS_LOG_DIR > "$l1_host_build/l1-gui.env"
printf '%s\n' "$l1_host_build/l1-gui.env"
```

빈 도메인 및 포트를 확인한 뒤 각 터미널에서 `source "$L1_ENV"`를 실행한다. 호스트 계정에 docker 그룹이 새로 추가됐다면 다시 로그인하거나 Docker 명령을 실행할 터미널에서 `newgrp docker` 후 환경 파일을 다시 읽는다.

```bash
# A · Isaac GUI, robot1만 생성하고 타임라인 자동 시작
cd "$L1_REPO"
ISAAC_LOG_PATH="$l1_host_build/isaac-gui.log" \
  bash isaacpjt/repair_shop/run_isaac.sh --robots robot1 --physics-lidar --play-on-start
```

```bash
# B · Isaac GUI의 장면과 타임라인이 준비된 뒤
source "$L1_ROS_PREFIX/setup.bash"
source "$l1_host_build/install/setup.bash"
ros2 launch repair_bringup pc_a.launch.py robots:=robot1 fake_manip:=true \
  2>&1 | tee "$l1_host_build/nav2-gui.log"
```

```bash
# C · 태블릿 경로를 포함한 연속 목적지 검증에 사용
source "$L1_ROS_PREFIX/setup.bash"
source "$l1_host_build/install/setup.bash"
mkdir -p "$l1_host_build/web-tmp"
TMPDIR="$l1_host_build/web-tmp" ros2 launch repair_web web.launch.py \
  http_port:=18080 ws_port:=19090 2>&1 | tee "$l1_host_build/web-gui.log"
```

```bash
# D · B의 Nav2 lifecycle이 active이고 robot1이 charge_A에서 정차한 뒤
source "$L1_ROS_PREFIX/setup.bash"
source "$l1_host_build/install/setup.bash"
cd "$L1_REPO"
ros2 service call /robot1/request_nomotion_update std_srvs/srv/Empty '{}'
# 취소·정차·복귀 프로브. 이전 결과를 재사용할 때는 생략한다.
bash tools/l1/gpu-final.sh "$L1_ADAPTER" "$ROS_DOMAIN_ID" "$L1_RUNS"
# charge_A 복귀 증거를 재사용하고 나머지 11곳 도착 및 6곳 거절을 검사한다.
# 호스트 Python에 websockets가 필요하다.
/usr/bin/python3 -c 'import websockets'
L1_PROBE=destinations bash tools/l1/gpu-final.sh "$L1_ADAPTER" "$ROS_DOMAIN_ID" "$L1_RUNS"
```

예상 결과는 기준 시험 `charge_A` 복귀 1곳, 연속 시험 실제 도착 11곳 및 정책 차단 6곳이다. 전체 인수 판정과 실패 원인은 [RTX 2060 검증 기록](experiments/issue_026_rmf_backend/run_20261214_rtx2060_cS2yil1o/report.md)에 있다. GUI 모드는 재현 절차이며 보존된 물리 시험은 Headless에서 실행했다.

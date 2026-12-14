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

## Graph 재생성

```bash
PYTHONPATH=repair_common python3 -m repair_common.rmf_graph \
  --common repair_common/config --map repair_navigation/maps/shop.yaml \
  --nav repair_navigation/params/nav2_params.yaml --out "$out/graph" --plot
```

[정비소 그래프](docs/l1/shop-l1-graph.png)의 청록색은 원형 여유를 검증한 lane, 주황 점선은 CPU 후보 lane이다. PC A의 Nav2/지도 설정과 Common 좌표 원본을 그대로 사용한다. [통합 보고서](L1_INTEGRATION_REPORT.md)의 현장 미검증 항목을 확인한다.

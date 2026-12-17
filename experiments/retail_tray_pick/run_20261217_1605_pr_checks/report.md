# PR 검증 (브랜치 기준)

목적: PR 변경의 회귀 및 배치 검사. 조건: IsaacSim01, `b27c505`, 최신 main 미통합, CPU Python.

`./test.sh`는 264개 통과(exit 0). 시스템 Python의 `python3 tools/layout/check_shop.py`는 pxr 미설치로 실패(exit 1); `python3 -m venv --system-site-packages /tmp/retail-pr123-venv` 후 `pip install usd-core`를 실행하고 `/tmp/retail-pr123-venv/bin/python tools/layout/check_shop.py`로 재실행해 모두 통과(exit 0).

최신 main 통합 및 Isaac 물리·카메라/팔 접촉·실물 검증은 미실행. 로그는 IsaacSim01 로컬의 `/tmp/retail-pr123-test.log`, `/tmp/retail-pr123-layout.log`, `/tmp/retail-pr123-layout-venv.log`에 있다. 공유 저장소가 아니다.

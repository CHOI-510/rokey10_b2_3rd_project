# run_20261214T045755616268Z_jeong-xps_issue_040_dual_tray_9a9d33eb

## 목적과 조건

- 목적 | 자기 트레이 안착 조건 및 PLACE 재파지 검증
- 가설 | N/A
- 구성 | Jazzy CPU/Fake, Isaac 미실행
- 관련 이슈 | 40
- Git | verify/pr40-dual-tray-grasp / 552adfc05d41bea194c02b52cc0404a501cfe008
- 환경 | jeong-xps · Linux-7.0.0-44-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
bash -c 'python3 --version && python3 -m compileall -q isaacpjt/repair_shop && python3 -m pytest -q repair_bringup/test/test_spawn_bringup.py && bash test.sh'
```

- 시작 / 종료 | 2026-12-14T04:57:55.678699+00:00 / 2026-12-14T04:58:01.842712+00:00
- 명령 종료 결과 | FAIL (1)
- 원본 로그 | `/home/eunjeong/repair_pr_integration/physical-grasp-integration/experiments/issue_040_dual_tray/run_20261214T045755616268Z_jeong-xps_issue_040_dual_tray_9a9d33eb/logs/stdout-stderr.log` (7572 bytes, 개발 노트북 로컬)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | 없음

## 해석과 재현

- bringup 25 통과, 1 실패. CPU 대역이 회전 행렬 헬퍼를 생략해 잘못된 트레이 검사에서 예외가 발생했다. 기존 헬퍼를 사용하도록 대역을 수정했다.
- 벽시계 6.16 s. [시스템 표본](resources.csv).
- 실제 그립력, 물리 안착, 이동 중 트레이 유지, 재파지, 실제 두 대 실행 중첩은 NOT TESTED.
- [실행 명령](commands.sh), [시험 설정](config/pr40.yaml), [소스 diff](source.diff).

# run_20261216T041727347590Z_jeong_rmf_p0_motion_tf_5d9a9182

## 목적과 조건

- 목적 | P0 수정 전후 전체 단위 회귀
- 가설 | 기본 MoveTo.mode를 TRANSIT/FINAL로 전달하고 TF sim/wall 진단을 분리하면 waypoint 정차 원인과 stale 차단 상태를 재현 가능하게 관찰하며 안전 정지 조건은 유지된다
- 구성 | desktop CPU/Fake, ROS domain 137, localhost discovery, 기준 ad9b8a8, 별도 workspace, 실 Isaac 물리 없음
- 관련 이슈 | N/A
- Git | fix-rmf-p0-motion-tf-stop / ad9b8a80c00acf71cba700482e6f027b03735c56
- 환경 | jeong · Linux-6.8.0-151-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
./test.sh
```

- 시작 / 종료 | 2026-12-16T04:17:27.392115+00:00 / 2026-12-16T04:18:11.564688+00:00
- 명령 종료 결과 | PASS (0)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | 없음

## 해석과 재현

전체 테스트 347건 통과, 종료 코드 0 (43.34 s). 수정 전 targeted run은 22 pass / 3 fail로 launch mode 기본값 및 진단 누락을 재현했다. 수정 후 targeted 26건 통과. 상세 root cause, 결과 해석, 측정 한계는 [실험 요약](../README.md)을 참조한다.

![실측 그래프](figures/measurements.png)

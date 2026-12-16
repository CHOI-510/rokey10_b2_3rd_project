# run_20261216T042059294403Z_jeong_rmf_p0_motion_tf_3af0c8e1

## 목적과 조건

- 목적 | P0 수정 후 Fake 시스템 smoke
- 가설 | domain 137의 Fake 로봇에서 기존 전체 시나리오가 회귀 없이 완료되고 별도 DB를 사용한다
- 구성 | desktop CPU/Fake, ROS domain 137, localhost discovery, 별도 DB와 로그, 실 Isaac 물리 없음
- 관련 이슈 | N/A
- Git | fix-rmf-p0-motion-tf-stop / ad9b8a80c00acf71cba700482e6f027b03735c56
- 환경 | jeong · Linux-6.8.0-151-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
./test.sh --smoke
```

- 시작 / 종료 | 2026-12-16T04:20:59.340359+00:00 / 2026-12-16T04:23:33.714003+00:00
- 명령 종료 결과 | PASS (0)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | 없음

## 해석과 재현

Fake smoke에서 347 tests 통과, T001이 WORKING→ASSISTING→SUCCESS로 종료 (exit 0). domain 137 localhost discovery와 별도 DB를 사용했다. 실제 Isaac physics 검증은 수행하지 않았다. 상세 root cause, 한계와 미측정 수치는 [실험 요약](../README.md)을 참조한다.

![실측 그래프](figures/measurements.png)

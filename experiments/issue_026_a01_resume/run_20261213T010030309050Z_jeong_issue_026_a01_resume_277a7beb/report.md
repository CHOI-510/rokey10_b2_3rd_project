# run_20261213T010030309050Z_jeong_issue_026_a01_resume_277a7beb

관제 선행 취소 경쟁 조건의 제어된 기준 재현 · 계측 전용 0.5 s adapter 지연, f04d7ec, A01 v6, Fake wall time

실패 재현. 닫힌 booking에 0.5초 계측 지연을 넣자 관제가 먼저 취소했고, 원본 verifier는 REFUSED 대기 40초에서 종료했다.

종료 코드 1, 실행 벽시계 62.005 s. 명령과 환경은 [재현 명령](commands.sh) 및 [메타데이터](metadata.json)에 있다. 원본 stdout/stderr, 설정과 샘플은 실행 호스트에서 `/home/eunjeong/rmf_sprint_A/handoffs/A01-resume.sOzgMIbu/runs/issue_026_a01_resume/run_20261213T010030309050Z_jeong_issue_026_a01_resume_277a7beb`로 접근한다. 물리 및 시뮬레이션 시계는 NOT TESTED 또는 N/A다.

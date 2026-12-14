# run_20261213T005309412302Z_jeong_issue_026_a01_resume_6abfa41b

A03 선택 통합 후 Phase C 전체 Fake 회귀 · pinned f04d7ec + 검증 패치, Docker network none, Fake, wall time

실패. FSM/RMF와 관제 재기동 초반은 통과. adapter가 원장 밖 booking을 취소했으나 verifier가 underway 이벤트를 요구해 fresh cancellation timeout이 발생했다.

종료 코드 1, 실행 벽시계 275.636 s. 명령과 환경은 [재현 명령](commands.sh) 및 [메타데이터](metadata.json)에 있다. 원본 stdout/stderr, 설정과 샘플은 실행 호스트에서 `/home/eunjeong/rmf_sprint_A/handoffs/A01-resume.sOzgMIbu/runs/issue_026_a01_resume/run_20261213T005309412302Z_jeong_issue_026_a01_resume_6abfa41b`로 접근한다. 물리 및 시뮬레이션 시계는 NOT TESTED 또는 N/A다.

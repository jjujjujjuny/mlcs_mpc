# 12-04 sim-to-real 스크립트

1. `runs_20261204_hpm.tar.gz` 를 `<작업폴더>/../w3/data/` 에 푼다 (drive_*.csv)
2. 이 폴더의 파일을 `<작업폴더>/` 에 복사한 뒤 `mkdir out && ./run_all.sh` → 16 조건 × 60 s (메인 PC 8 병렬 약 15 분)
   + 비율 1.05 판: `python cl_sim.py con_v59_Nc_1204s con Nc 1204s 5.9 141845 60` (M·N 도 같은 꼴)
3. `~/hpm-venv/bin/python ana.py` → `figs/summary.csv` + 그림 4 장, `S=<작업폴더> ./gifs.sh` → 움짤 4 개

cl_sim.py 인자: 이름 제어기(con|M|N) 시뮬차(H45|Nc) 로우레벨(none|1126|1204|1204s) v_max 시작run 길이s.
MPC 는 main `hypermpc/ocp_worker.py` 를 그대로 띄우고, 차는 mpcc-v2 worktree 의 `env/simulator.py` 를 쓴다 (경로는 파일 위쪽).

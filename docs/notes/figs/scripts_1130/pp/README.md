# TRCBF nominal pure pursuit 최적화 (2026-11-30, 젯슨 comms 1744 부탁)

- `pp_sim.py` — origin/trcbf a5092d6 의 TrcbfController (method none) 를 v2 Simulator (실차 식별값) 위에서. trcbf 코어는 `git archive origin/trcbf src/trcbf_ros/trcbf_ros/core src/trcbf_ros/config` 를 `trcbf/` 에 풀어 둔 것을 import 한다 (경로는 스크래치 기준 — 옮기면 S·WP·CENTER 고칠 것)
- `sweep.py A|B out.jsonl` — A: 상수 속도 L_d × v (0.5~3.0), B: 곡률 속도 프로파일 a_lat × L_d × v_ref (1.5~3.0). seed 3 개
- `agg.py file [-p] [-v]` — 비용·최적값 표. `check.py` — L_d = 0.5 + 0.33·v 확인, 잡음 끔, 지금 yaml 값
- 결과·해석: main `docs/comms/2026-11-30_1943_main_purepursuit_최적화.md`

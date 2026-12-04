#!/bin/bash
set -e
S=${S:-$PWD}   # cl_sim.py 를 돌린 폴더 (out/ = 시뮬 CSV, ../w3/data = runs_20261204_hpm 풀어 둔 곳)
O=$S/figs; R=$S/../w3/data; Q=$S/out
cd ~/Desktop/hypermpc/mlcs_mpc
~/hpm-venv/bin/python tools/race_gif.py --track megalab_wide3 --out $O/gif_con_real_vs_sim.gif --title '상수 MPC (H45) v5.9 — 실차 vs 시뮬 (N_const + 로우레벨 12-04)'   --car $R/drive_20261204_141845_con_v59.csv:7:2:실차:#2c3e50 --car $Q/con_v59_Nc_1204.csv:3:2:시뮬:#e74c3c
~/hpm-venv/bin/python tools/race_gif.py --track megalab_wide3 --out $O/gif_M1203_real_vs_sim.gif --title 'HyperMPC M_1203 v5.9 — 실차 vs 시뮬 (N_const + 로우레벨 12-04)'   --car $R/drive_20261204_142046_hpm_v59.csv:8:2:실차:#2c3e50 --car $Q/M_v59_Nc_1204.csv:3:2:시뮬:#e74c3c
~/hpm-venv/bin/python tools/race_gif.py --track megalab_wide3 --out $O/gif_N1204_real_vs_sim.gif --title 'HyperMPC N_1204 v5.9 — 실차 vs 시뮬 (N_const + 로우레벨 12-04)'   --car $R/drive_20261204_141638_hpm_v59.csv:5:2:실차:#2c3e50 --car $Q/N_v59_Nc_1204.csv:3:2:시뮬:#e74c3c
~/hpm-venv/bin/python tools/race_gif.py --track megalab_wide3 --out $O/gif_sim_3ctrl.gif --title '시뮬 (N_const + 로우레벨 12-04) — 상수 · M_1203 · N_1204, v5.9'   --car $Q/con_v59_Nc_1204.csv:3:2:상수:#2e86de --car $Q/M_v59_Nc_1204.csv:3:2:M_1203:#e74c3c --car $Q/N_v59_Nc_1204.csv:3:2:N_1204:#27ae60

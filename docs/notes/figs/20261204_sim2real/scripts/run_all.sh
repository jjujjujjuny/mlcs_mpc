#!/bin/bash
cd "$(dirname "$0")"
P=~/hpm-venv/bin/python
jobs=()
for c in "con 141845" "M 142046"; do set -- $c
  for pl in H45 Nc; do for ll in none 1126 1204; do
    jobs+=("${1}_v59_${pl}_${ll} $1 $pl $ll 5.9 $2 60"); done; done; done
for pl in H45 Nc; do jobs+=("N_v59_${pl}_1204 N $pl 1204 5.9 141638 60" "N_v30_${pl}_1204 N $pl 1204 3.0 141314 60"); done
printf '%s\n' "${jobs[@]}" | xargs -P 8 -L 1 sh -c "$P cl_sim.py \$0 \$1 \$2 \$3 \$4 \$5 \$6 > out/\$0.txt 2>&1"
echo 모두끝

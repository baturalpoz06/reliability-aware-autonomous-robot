#!/usr/bin/env bash
# Task 8 Stage 3 comparison (PREREGISTRATION.md section 3): configurations B, P, S x scenarios start2, heldout, turn,
# around x 2 repetitions, configuration order rotated per block. Run from the repository root. Never overwrites.
source install/setup.bash
set -u
OUT=${RAR_T8C_OUT:-results/task8/comparison}
if [ -e "$OUT/trials_console.log" ]; then echo "refusing to overwrite $OUT" >&2; exit 2; fi
mkdir -p "$OUT"
ident() { python3 -c "import json; from rar_sim_bringup.provenance import source_identity as s; print(json.dumps(s()))"; }
ident > $OUT/source_identity_start.json
sha256sum results/task8/configs/*.yaml results/task8/PREREGISTRATION.md src/rar_sim_bringup/params/nav2_params.yaml > $OUT/frozen_sha256.txt
date -Iseconds > $OUT/start.txt
ORDERS=("B P S" "P S B" "S B P")
d=120; k=0
for rep in 01 02; do
  for s in start2 heldout turn around; do
    for c in ${ORDERS[$((k % 3))]}; do
      id=t8c_${c}_${s}_${rep}
      echo "=== $(date +%T) $id domain $d" | tee -a $OUT/trials_console.log
      timeout 400 ros2 run rar_sim_bringup rar_nav2_experiment --mode scenario --scenario $s \
        --params-file results/task8/configs/$c.yaml --run-id $id --domain-id $d --out $OUT \
        --prereg results/task8/PREREGISTRATION.md > $OUT/stdout_$id.txt 2>&1
      echo "$id exit=$?" | tee -a $OUT/trials_console.log
      d=$((d+1))
    done
    k=$((k+1))
  done
done
date -Iseconds > $OUT/end.txt
ident > $OUT/source_identity_end.json
echo "=== $(date +%T) done" | tee -a $OUT/trials_console.log

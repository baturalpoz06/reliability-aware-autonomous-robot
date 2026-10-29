#!/usr/bin/env bash
# Task 8.1 Stage 2 runs (PREREGISTRATION.md §2). Run from the repository root. Never overwrites; every run is kept.
source install/setup.bash
set -u
OUT=results/task8_1/stage2
if [ -e "$OUT/trials_console.log" ]; then echo "refusing to overwrite $OUT" >&2; exit 2; fi
mkdir -p $OUT
ident() { python3 -c "import json; from rar_sim_bringup.provenance import source_identity as s; print(json.dumps(s()))"; }
ident > $OUT/source_identity_start.json
sha256sum results/task8_1/configs/*.yaml results/task8_1/bt/*.xml results/task8_1/PREREGISTRATION.md > $OUT/frozen_sha256.txt
run() {  # id domain config scenario [goal-timeout]
  echo "=== $(date +%T) $1" | tee -a $OUT/trials_console.log
  timeout 700 ros2 run rar_sim_bringup rar_nav2_experiment --mode scenario --scenario $4 \
    --params-file results/task8_1/configs/$3.yaml --run-id $1 --domain-id $2 --out $OUT \
    --prereg results/task8_1/PREREGISTRATION.md ${5:+--goal-timeout $5} > $OUT/stdout_$1.txt 2>&1
  echo "$1 exit=$?" | tee -a $OUT/trials_console.log
}
run t81_pc_rotate_P       60 P            rotate
run t81_nc_immobile_P     61 P_immobile   turn 240
run t81_nc_transblock_P   62 P_transblock turn 240
run t81_nc_transblock_R   63 R_transblock turn 240
run t81_nc_immobile_R     64 R_immobile   turn 240
run t81_pc_rotate_R       65 R            rotate
run t81_pc_unmapped_R     66 R            unmapped
ident > $OUT/source_identity_end.json
echo "=== $(date +%T) done" | tee -a $OUT/trials_console.log

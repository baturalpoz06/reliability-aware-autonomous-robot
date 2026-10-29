#!/usr/bin/env bash
# Task 7 measured trials (results/task7/PREREGISTRATION.md section 4 and Amendment 1). Run from the repository root.
# Every trial is a fresh launch; failures are kept and never rerun under the same ID.
# Post-trial edit (2026-10-18, after the acceptance review): RAR_T7_OUT override and the overwrite guard were added.
# The 12 measured trials ran with OUT fixed to results/task7 and without the guard.
source install/setup.bash   # before set -u: colcon's setup script reads unset variables
set -u
OUT=${RAR_T7_OUT:-results/task7}
if [ -e "$OUT/t7_turn_01.json" ]; then echo "refusing to overwrite existing trials in $OUT" >&2; exit 2; fi
mkdir -p "$OUT"
cp -n results/task7/PREREGISTRATION.md "$OUT/" 2>/dev/null || true
ident() { python3 -c "import json; from rar_sim_bringup.provenance import source_identity as s; print(json.dumps(s()))"; }
ident > $OUT/trials_source_identity.json
sha256sum src/rar_sim_bringup/params/nav2_params.yaml $OUT/PREREGISTRATION.md > $OUT/trials_frozen_sha256.txt
date -Iseconds > $OUT/trials_start.txt
run() {  # scenario run-id domain
  echo "=== $(date +%T) $2" | tee -a $OUT/trials_console.log
  timeout 400 ros2 run rar_sim_bringup rar_nav2_experiment --mode scenario --scenario "$1" --run-id "$2" \
    --domain-id "$3" --out $OUT --prereg $OUT/PREREGISTRATION.md > $OUT/stdout_$2.txt 2>&1
  echo "$2 exit=$?" | tee -a $OUT/trials_console.log
}
d=171
for k in 01 02 03; do
  for s in turn around start2; do run $s t7_${s}_$k $d; d=$((d+1)); done
done
d=190
for k in 01 02 03; do run heldout t7_heldout_$k $d; d=$((d+1)); done
date -Iseconds > $OUT/trials_end.txt
ident > $OUT/post_trials_source_identity.json
echo "=== $(date +%T) trials done" | tee -a $OUT/trials_console.log

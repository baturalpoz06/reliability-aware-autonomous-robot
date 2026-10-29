#!/usr/bin/env bash
# Task 8.2 Stage 3 (PREREGISTRATION.md §2 + Amendment 1): F3x contact controls, then F4x navigation with C27.
# One run each, every run kept, no retries. Run from the repository root.
source install/setup.bash
set -u
OUT=results/task8_2/stage3
if [ -e "$OUT/trials_console.log" ]; then echo "refusing to overwrite $OUT" >&2; exit 2; fi
mkdir -p $OUT
ident() { python3 -c "import json; from rar_sim_bringup.provenance import source_identity as s; print(json.dumps(s()))"; }
ident > $OUT/source_identity_start.json
sha256sum results/task8_2/configs/C27.yaml results/task8_2/PREREGISTRATION.md src/rar_sim_bringup/behavior_trees/*.xml \
  install/rar_gz_watchdog/lib/librar_cmd_vel_watchdog.so > $OUT/frozen_sha256.txt
echo "=== $(date +%T) F3x contact" | tee -a $OUT/trials_console.log
timeout 600 python3 results/task8_2/contact/contact_controls.py > results/task8_2/contact/console.log 2>&1
echo "F3x exit=$?" | tee -a $OUT/trials_console.log
d=220
for s in around start2 heldout pillar_rot_42 pillar_rot_45; do
  id=t82_f4_$s
  echo "=== $(date +%T) $id" | tee -a $OUT/trials_console.log
  timeout 400 ros2 run rar_sim_bringup rar_nav2_experiment --mode scenario --scenario $s --run-id $id --domain-id $d \
    --out $OUT --prereg results/task8_2/PREREGISTRATION.md --params-file results/task8_2/configs/C27.yaml \
    > $OUT/stdout_$id.txt 2>&1
  echo "$id exit=$?" | tee -a $OUT/trials_console.log
  d=$((d+1))
done
ident > $OUT/source_identity_end.json
echo "=== $(date +%T) done" | tee -a $OUT/trials_console.log

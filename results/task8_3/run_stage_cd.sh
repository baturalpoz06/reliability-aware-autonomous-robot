#!/usr/bin/env bash
# Task 8.3 Stages C (G4) and D/E (PREREGISTRATION.md §2-3): package configuration at robot_radius 0.30. One run per ID,
# every run kept, no retries; domain IDs 165-199 (valid range 0-232). Run from the repository root.
source install/setup.bash
set -u
OUT=results/task8_3/runs
if [ -e "$OUT/trials_console.log" ]; then echo "refusing to overwrite $OUT" >&2; exit 2; fi
mkdir -p $OUT
P=results/task8_3/PREREGISTRATION.md
ident() { python3 -c "import json; from rar_sim_bringup.provenance import source_identity as s; print(json.dumps(s()))"; }
ident > $OUT/source_identity_start.json
sha256sum src/rar_sim_bringup/params/nav2_params.yaml results/task8_3/configs/*.yaml results/task8_3/bt/*.xml \
  src/rar_sim_bringup/behavior_trees/*.xml $P install/rar_gz_watchdog/lib/librar_cmd_vel_watchdog.so > $OUT/frozen_sha256.txt
echo "=== $(date +%T) G4 contact" | tee -a $OUT/trials_console.log
timeout 900 python3 results/task8_3/contact/contact_controls.py > results/task8_3/contact/console.log 2>&1
echo "G4 exit=$?" | tee -a $OUT/trials_console.log
d=165
run() {
  local id=$1; shift
  if [ $d -gt 232 ]; then echo "domain id $d out of range" | tee -a $OUT/trials_console.log; exit 3; fi
  echo "=== $(date +%T) $id (domain $d)" | tee -a $OUT/trials_console.log
  timeout 420 ros2 run rar_sim_bringup rar_nav2_experiment --run-id $id --domain-id $d --out $OUT --prereg $P "$@" \
    > $OUT/stdout_$id.txt 2>&1
  local rc=$?
  echo "$id exit=$rc" | tee -a $OUT/trials_console.log
  if [ $rc -eq 2 ]; then echo "argument error: stopping" | tee -a $OUT/trials_console.log; exit 2; fi
  d=$((d+1))
}
run t83_rotate --mode scenario --scenario rotate
run t83_turn --mode scenario --scenario turn
for k in 1 2 3; do
  for s in around start2 heldout; do run t83_${s}_$k --mode scenario --scenario $s; done
done
run t83_heldout8 --mode scenario --scenario heldout8
run t83_heldout83 --mode scenario --scenario heldout83
run t83_unmapped --mode scenario --scenario unmapped
run t83_pillar_rot_50 --mode scenario --scenario pillar_rot_50
run t83_pillar_rot_45 --mode scenario --scenario pillar_rot_45
run t83_immobile --mode scenario --scenario turn --goal-timeout 120 --params-file results/task8_3/configs/C30_immobile.yaml
run t83_ts1_bt12s --mode scenario --scenario heldout --params-file results/task8_3/configs/C30_ts12.yaml
run t83_ts2_cancel --mode scenario --scenario heldout --goal-timeout 12
run t83_cm --mode cm --cm-speed 0.10
ident > $OUT/source_identity_end.json
echo "=== $(date +%T) done" | tee -a $OUT/trials_console.log

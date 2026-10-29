#!/usr/bin/env bash
# Task 8.2 continuation of run_final.sh: its runs 5-12 were never executed (domain IDs 233-241 exceed the valid range
# 0-232, rejected by argparse before any launch; stdout kept in results/task8_2/final/). Same frozen source and package
# configuration, same run IDs and arguments, valid domain IDs 140-148, separate directory. No run is a retry.
source install/setup.bash
set -u
FINAL=${FINAL:?set FINAL}
OUT=results/task8_2/final_cont
if [ -e "$OUT/trials_console.log" ]; then echo "refusing to overwrite $OUT" >&2; exit 2; fi
mkdir -p $OUT
P=results/task8_2/PREREGISTRATION.md
ident() { python3 -c "import json; from rar_sim_bringup.provenance import source_identity as s; print(json.dumps(s()))"; }
ident > $OUT/source_identity_start.json
sha256sum src/rar_sim_bringup/params/nav2_params.yaml results/task8_2/configs/${FINAL}_immobile.yaml \
  src/rar_sim_bringup/behavior_trees/*.xml $P install/rar_gz_watchdog/lib/librar_cmd_vel_watchdog.so > $OUT/frozen_sha256.txt
run() {
  local id=$1 d=$2; shift 2
  echo "=== $(date +%T) $id" | tee -a $OUT/trials_console.log
  timeout 400 ros2 run rar_sim_bringup rar_nav2_experiment --run-id $id --domain-id $d --out $OUT --prereg $P "$@" \
    > $OUT/stdout_$id.txt 2>&1
  echo "$id exit=$?" | tee -a $OUT/trials_console.log
}
run t82_ctl_immobile 140 --mode scenario --scenario turn --goal-timeout 120 \
  --params-file results/task8_2/configs/${FINAL}_immobile.yaml
d=141
for s in turn around start2 heldout heldout8 unmapped pillar_rot_42; do
  run t82_fin_$s $d --mode scenario --scenario $s
  d=$((d+1))
done
run t82_fin_cm $d --mode cm --cm-speed 0.10
ident > $OUT/source_identity_end.json
echo "=== $(date +%T) done" | tee -a $OUT/trials_console.log

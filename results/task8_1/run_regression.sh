#!/usr/bin/env bash
# Task 8.1 §5 final focused regression with the final package configuration (bounded BT adopted). Every run kept.
source install/setup.bash
set -u
OUT=results/task8_1/regression
if [ -e "$OUT/trials_console.log" ]; then echo "refusing to overwrite $OUT" >&2; exit 2; fi
mkdir -p $OUT
ident() { python3 -c "import json; from rar_sim_bringup.provenance import source_identity as s; print(json.dumps(s()))"; }
ident > $OUT/source_identity_start.json
sha256sum src/rar_sim_bringup/params/nav2_params.yaml src/rar_sim_bringup/behavior_trees/*.xml results/task8_1/PREREGISTRATION.md install/rar_gz_watchdog/lib/librar_cmd_vel_watchdog.so > $OUT/frozen_sha256.txt
d=80
for s in rotate turn around start2 heldout heldout8 unmapped; do
  id=t81_reg_$s
  echo "=== $(date +%T) $id" | tee -a $OUT/trials_console.log
  timeout 400 ros2 run rar_sim_bringup rar_nav2_experiment --mode scenario --scenario $s --run-id $id --domain-id $d \
    --out $OUT --prereg results/task8_1/PREREGISTRATION.md > $OUT/stdout_$id.txt 2>&1
  echo "$id exit=$?" | tee -a $OUT/trials_console.log
  d=$((d+1))
done
id=t81_reg_cm
echo "=== $(date +%T) $id" | tee -a $OUT/trials_console.log
timeout 400 ros2 run rar_sim_bringup rar_nav2_experiment --mode cm --cm-speed 0.10 --run-id $id --domain-id $d \
  --out $OUT --prereg results/task8_1/PREREGISTRATION.md > $OUT/stdout_$id.txt 2>&1
echo "$id exit=$?" | tee -a $OUT/trials_console.log
ident > $OUT/source_identity_end.json
echo "=== $(date +%T) done" | tee -a $OUT/trials_console.log

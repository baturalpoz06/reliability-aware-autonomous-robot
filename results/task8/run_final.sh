#!/usr/bin/env bash
# Task 8 final frozen-configuration trials (PREREGISTRATION.md section 7). Package params = the frozen configuration.
# turn, around, start2, heldout, heldout8 x 3 (interleaved by repetition), unmapped x 3, cm x 3 (0.10, 0.10, 0.15 m/s).
# Run from the repository root. Never overwrites; every run is kept.
source install/setup.bash
set -u
OUT=${RAR_T8F_OUT:-results/task8/final}
if [ -e "$OUT/trials_console.log" ]; then echo "refusing to overwrite $OUT" >&2; exit 2; fi
mkdir -p "$OUT"
ident() { python3 -c "import json; from rar_sim_bringup.provenance import source_identity as s; print(json.dumps(s()))"; }
ident > $OUT/source_identity_start.json
sha256sum src/rar_sim_bringup/params/nav2_params.yaml results/task8/PREREGISTRATION.md install/rar_gz_watchdog/lib/librar_cmd_vel_watchdog.so > $OUT/frozen_sha256.txt
date -Iseconds > $OUT/start.txt
run() {  # run-id domain args...
  local id=$1 d=$2; shift 2
  echo "=== $(date +%T) $id domain $d" | tee -a $OUT/trials_console.log
  timeout 400 ros2 run rar_sim_bringup rar_nav2_experiment "$@" --run-id $id --domain-id $d --out $OUT \
    --prereg results/task8/PREREGISTRATION.md > $OUT/stdout_$id.txt 2>&1
  echo "$id exit=$?" | tee -a $OUT/trials_console.log
}
d=160
for k in 01 02 03; do
  for s in turn around start2 heldout heldout8; do run t8_${s}_$k $d --mode scenario --scenario $s; d=$((d+1)); done
done
for k in 01 02 03; do run t8_unmapped_$k $d --mode scenario --scenario unmapped; d=$((d+1)); done
run t8_cm_01 $d --mode cm --cm-speed 0.10; d=$((d+1))
run t8_cm_02 $d --mode cm --cm-speed 0.10; d=$((d+1))
run t8_cm_03 $d --mode cm --cm-speed 0.15; d=$((d+1))
date -Iseconds > $OUT/end.txt
ident > $OUT/source_identity_end.json
echo "=== $(date +%T) done" | tee -a $OUT/trials_console.log

#!/usr/bin/env bash
# Task 8.1 F3 (PREREGISTRATION.md §4): Nav2 in-place half turns next to pillar (-1.1, 0), package configuration.
source install/setup.bash
set -u
OUT=results/task8_1/stage4
if [ -e "$OUT/trials_console.log" ]; then echo "refusing to overwrite $OUT" >&2; exit 2; fi
mkdir -p $OUT
python3 -c "import json; from rar_sim_bringup.provenance import source_identity as s; print(json.dumps(s()))" > $OUT/source_identity_start.json
sha256sum src/rar_sim_bringup/params/nav2_params.yaml src/rar_sim_bringup/behavior_trees/*.xml results/task8_1/PREREGISTRATION.md > $OUT/frozen_sha256.txt
d=70
for s in pillar_rot_42 pillar_rot_40; do
  id=t81_f3_$s
  echo "=== $(date +%T) $id" | tee -a $OUT/trials_console.log
  timeout 400 ros2 run rar_sim_bringup rar_nav2_experiment --mode scenario --scenario $s --run-id $id --domain-id $d \
    --out $OUT --prereg results/task8_1/PREREGISTRATION.md > $OUT/stdout_$id.txt 2>&1
  echo "$id exit=$?" | tee -a $OUT/trials_console.log
  d=$((d+1))
done
python3 -c "import json; from rar_sim_bringup.provenance import source_identity as s; print(json.dumps(s()))" > $OUT/source_identity_end.json

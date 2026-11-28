#!/usr/bin/env bash
# Task 9 Stage 6 (PREREGISTRATION.md §5 and Amendment 4): targeted shutdown trials on the frozen source.
# One run per ID, sequential, no retries; domain IDs 213-219. Run from the repository root, nothing else running.
source /opt/ros/jazzy/setup.bash
source install/setup.bash
set -u
OUT=${RAR_T9F_OUT:-results/task9/final}   # final2 = rerun after the aborted attempt 1 (Amendment 5)
P=${RAR_T9F_PFX:-t9f}                      # run-ID prefix; t9f2 for the rerun (IDs stay unique)
if [ -e "$OUT/trials_console.log" ]; then echo "refusing to overwrite $OUT" >&2; exit 2; fi
mkdir -p $OUT/m0 $OUT/m1 $OUT/m2 $OUT/m5
ident() { python3 -c "import json; from rar_sim_bringup.provenance import source_identity as s; print(json.dumps(s()))"; }
ident > $OUT/source_identity_start.json
sha256sum results/task9/PREREGISTRATION.md results/task9/tools/shutdown_probe.py > $OUT/frozen_sha256.txt
probe() {  # cell n prefix domain
  echo "=== $(date +%T) $1 x$2 ($3, domain $4)" | tee -a $OUT/trials_console.log
  timeout 1800 python3 results/task9/tools/shutdown_probe.py $1 --n $2 --prefix $3 --out $OUT/${1,,} --domain $4 \
    >> $OUT/trials_console.log 2>&1
  echo "$3 exit=$?" | tee -a $OUT/trials_console.log
}
probe M0 10 ${P}_m0 213
probe M1 10 ${P}_m1 214
probe M2 10 ${P}_m2 215
d=216
for s in turn heldout83 rotate; do
  id=${P}_m5_$s
  echo "=== $(date +%T) $id (domain $d)" | tee -a $OUT/trials_console.log
  timeout 420 ros2 run rar_sim_bringup rar_nav2_experiment --mode scenario --scenario $s --run-id $id --domain-id $d \
    --out $OUT/m5 --prereg results/task9/PREREGISTRATION.md > $OUT/m5/stdout_$id.txt 2>&1
  echo "$id exit=$?" | tee -a $OUT/trials_console.log
  d=$((d+1))
done
pgrep -af 'gz sim|ros2 launch|nav2|rar_' | grep -v pgrep > $OUT/leftovers_end.txt
ls /tmp/rar_world_*.sdf > $OUT/world_files_end.txt 2>/dev/null
ident > $OUT/source_identity_end.json
echo "=== $(date +%T) done" | tee -a $OUT/trials_console.log

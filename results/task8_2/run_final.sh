#!/usr/bin/env bash
# Task 8.2 Stages 4-5 (PREREGISTRATION.md §3, §5): with the frozen final package configuration. One run each, every run
# kept, no retries. Run from the repository root after `colcon build --symlink-install`.
#   FINAL=C27 bash results/task8_2/run_final.sh
source install/setup.bash
set -u
FINAL=${FINAL:?set FINAL to the final configuration name (e.g. C27)}
OUT=results/task8_2/final
if [ -e "$OUT/trials_console.log" ]; then echo "refusing to overwrite $OUT" >&2; exit 2; fi
mkdir -p $OUT
P=results/task8_2/PREREGISTRATION.md
ident() { python3 -c "import json; from rar_sim_bringup.provenance import source_identity as s; print(json.dumps(s()))"; }
ident > $OUT/source_identity_start.json
diff results/task8_2/configs/$FINAL.yaml src/rar_sim_bringup/params/nav2_params.yaml > $OUT/package_params_vs_final.txt 2>&1
echo "diff exit=$? (expected: only the robot_radius comments differ)" >> $OUT/package_params_vs_final.txt
sha256sum src/rar_sim_bringup/params/nav2_params.yaml install/rar_sim_bringup/share/rar_sim_bringup/params/nav2_params.yaml \
  results/task8_2/configs/${FINAL}_ts12.yaml results/task8_2/configs/${FINAL}_immobile.yaml \
  results/task8_2/bt/*.xml src/rar_sim_bringup/behavior_trees/*.xml $P \
  install/rar_gz_watchdog/lib/librar_cmd_vel_watchdog.so > $OUT/frozen_sha256.txt
run() {  # id domain args...
  local id=$1 d=$2; shift 2
  echo "=== $(date +%T) $id" | tee -a $OUT/trials_console.log
  timeout 400 ros2 run rar_sim_bringup rar_nav2_experiment --run-id $id --domain-id $d --out $OUT --prereg $P "$@" \
    > $OUT/stdout_$id.txt 2>&1
  echo "$id exit=$?" | tee -a $OUT/trials_console.log
}
# §3 timeout / stop (Stage 4)
run t82_ts1_bt12s 230 --mode scenario --scenario heldout --params-file results/task8_2/configs/${FINAL}_ts12.yaml
run t82_ts2_cancel 231 --mode scenario --scenario heldout --goal-timeout 12
# §5 controls
run t82_ctl_rotate 232 --mode scenario --scenario rotate
run t82_ctl_immobile 233 --mode scenario --scenario turn --goal-timeout 120 \
  --params-file results/task8_2/configs/${FINAL}_immobile.yaml
# §5 scenarios
d=234
for s in turn around start2 heldout heldout8 unmapped pillar_rot_42; do
  run t82_fin_$s $d --mode scenario --scenario $s
  d=$((d+1))
done
run t82_fin_cm $d --mode cm --cm-speed 0.10
ident > $OUT/source_identity_end.json
echo "=== $(date +%T) done" | tee -a $OUT/trials_console.log

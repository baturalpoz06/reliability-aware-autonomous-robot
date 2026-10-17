#!/usr/bin/env bash
# Task 6.1 measured batch (PREREGISTRATION.md §4). Sequential; each run owns its launch, domain and gz partition.
# Usage (repo root, after colcon build): bash results/task6_1/run_batch.sh
source install/setup.bash   # before `set -u`: colcon's setup scripts read unset variables
set -u
OUT=results/task6_1
PRE=$OUT/PREREGISTRATION.md
date -Is > $OUT/batch_start.txt; sha256sum $PRE >> $OUT/batch_start.txt; git rev-parse HEAD >> $OUT/batch_start.txt
run() { echo "=== $(date +%T) $*"; timeout 900 python3 -m rar_sim_bringup.watchdog_experiment run --out $OUT --prereg $PRE "$@" 2>&1 | tail -3; }
for i in 01 02 03 04 05; do run --mode plant --run-id wd_plant_$i --domain-id 180; done
for i in 01 02; do run --mode control --run-id wd_control_$i --domain-id 181; done
for i in 01 02 03 04 05; do run --mode smoother --run-id wd_smoother_$i --domain-id 182; done
for i in 01 02 03 04 05; do run --mode chain --run-id wd_chain_$i --domain-id 183; done
for i in 01 02 03; do echo "=== $(date +%T) goal $i"; timeout 900 python3 -m rar_sim_bringup.nav2_experiment --mode goal --run-id wd_goal_$i --domain-id 184 --out $OUT --prereg $PRE 2>&1 | tail -4; done
run --mode stop --variant plant --delays 0.0,1.0 --run-id wd_stop_plant_01 --domain-id 185
run --mode stop --variant plant --delays 0.3,2.0 --run-id wd_stop_plant_02 --domain-id 185
run --mode stop --variant plant --delays 0.0,3.0 --run-id wd_stop_plant_03 --domain-id 185
run --mode stop --variant nav2 --delays 1.0 --run-id wd_stop_nav2_01 --domain-id 186
run --mode stop --variant nav2 --delays 4.0 --run-id wd_stop_nav2_02 --domain-id 186
run --mode stop --variant competing --run-id wd_stop_competing_01 --domain-id 187
run --mode stop --variant no_bridge --run-id wd_stop_no_bridge_01 --domain-id 187
date -Is > $OUT/batch_end.txt
echo "=== batch done $(date +%T)"

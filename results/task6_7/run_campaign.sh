#!/usr/bin/env bash
# Task 6.7 final measured campaign (results/task6_7/PREREGISTRATION.md §5). Sequential, one launch at a time; the three
# repetitions are interleaved across all modes; unique run IDs; no retries (a failing run is kept and reported).
# Usage (repo root): bash results/task6_7/run_campaign.sh
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install > results/task6_7/campaign_build.log 2>&1 || { echo "BUILD FAILED"; exit 1; }
source install/setup.bash   # before `set -u`: colcon's setup scripts read unset variables
set -u
O=results/task6_7
C=$O/campaign
P=$O/PREREGISTRATION.md
DOMAIN=173
mkdir -p $C
export RAR_HANG_DIAG_DIR=$PWD/$C/hang_diag   # Amendment 1: ps and thread states of processes alive 2.5 s after SIGINT
[ -e $C/exits.txt ] && { echo "campaign output exists; refusing to overwrite"; exit 1; }
identity() { python3 -c "import json; from rar_sim_bringup.provenance import source_identity; print(json.dumps(source_identity()))"; }
leftovers() { pgrep -af '^gz sim|ros2 launch|nav2_|parameter_bridge' | grep -v pgrep || true; }

identity > $O/campaign_source_identity.json
date -Is > $O/campaign_start.txt
for t in test_watchdog_config test_command_watchdog; do
  ./build/rar_gz_watchdog/$t > $C/gtest_$t.txt 2>&1; echo "$t exit $?" | tee -a $C/exits.txt
done

run() {
  local id=$1; shift
  echo "=== $(date +%T) $id"
  timeout 900 python3 -m rar_sim_bringup.watchdog_experiment run --run-id $id --domain-id $DOMAIN --out $C --prereg $P \
    "$@" > $C/stdout_$id.txt 2>&1
  echo "$id exit=$?" | tee -a $C/exits.txt
  echo "== after $id" >> $C/leftovers.txt; leftovers >> $C/leftovers.txt
}

for i in 1 2 3; do
  for v in invalid_config malformed_timeout oversized_timeout missing_timeout aliased_topics missing_plugin valid_control; do
    run c67_fc_${v}_0$i --mode failclosed --variant $v
  done
  run c67_control_0$i --mode control
  run c67_chain_0$i --mode chain
done
run c67_plant_01 --mode plant
run c67_smoother_01 --mode smoother
echo "=== $(date +%T) c67_goal_01"
timeout 900 python3 -m rar_sim_bringup.nav2_experiment --mode goal --run-id c67_goal_01 --domain-id $DOMAIN --out $C \
  --prereg results/task6/PREREGISTRATION.md > $C/stdout_c67_goal_01.txt 2>&1
echo "c67_goal_01 exit=$?" | tee -a $C/exits.txt
echo "== after c67_goal_01" >> $C/leftovers.txt; leftovers >> $C/leftovers.txt

unset RAR_HANG_DIAG_DIR   # the suite runs under its usual conditions (no hang hook)
echo "=== $(date +%T) full suite"
date -Is > $O/suite_start.txt
colcon test --packages-select rar_gz_watchdog rar_sim_bringup --event-handlers console_direct+ > $O/colcon_test_task6_7.log 2>&1
colcon test-result --verbose > $O/colcon_test_result_task6_7.txt 2>&1; echo "test-result exit $?" >> $O/colcon_test_result_task6_7.txt
date -Is > $O/suite_end.txt
grep -E '^Summary|test-result exit' $O/colcon_test_result_task6_7.txt
B=$(ls -dt /tmp/pytest-of-$USER/pytest-[0-9]*/ | head -1); echo "pytest tmp: $B" >> $O/colcon_test_result_task6_7.txt
mkdir -p $O/suite_pytest
find "$B" -mindepth 1 -maxdepth 1 -type d -exec cp -rp {} $O/suite_pytest/ \;   # real directories only, no symlinks
leftovers > $O/suite_leftovers.txt
identity > $O/post_campaign_source_identity.json
date -Is > $O/campaign_end.txt
echo "=== $(date +%T) campaign done"

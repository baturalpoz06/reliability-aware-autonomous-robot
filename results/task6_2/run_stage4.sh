#!/usr/bin/env bash
# Task 6.2 Stage 4: final-binary verification. Sequential; unique run IDs and logs; never overwrites (stability_probe
# and the experiments refuse/obtain new names). Usage (repo root): bash results/task6_2/run_stage4.sh
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install > results/task6_2/stage4_build.log 2>&1 || { echo "BUILD FAILED"; exit 1; }
source install/setup.bash   # before `set -u`: colcon's setup scripts read unset variables
set -u
O=results/task6_2
# Diagnostic shim (Task 6.4): the binary is gitignored, so build it from its committed source if it is missing. It is
# used only for the focused series below (inline LD_PRELOAD), never for the experiments or the colcon suites.
[ -f $O/tools/ptrace_any.so ] || gcc -shared -fPIC -O2 -o $O/tools/ptrace_any.so $O/tools/ptrace_any.c || { echo "SHIM BUILD FAILED"; exit 1; }
python3 -c "import json; from rar_sim_bringup.provenance import source_identity; print(json.dumps(source_identity()))" > $O/stage4_source_identity.json
date -Is > $O/stage4_start.txt
echo "=== $(date +%T) focused: 20 normal Nav2 start/stop (diagnostic shim on)"
RAR_HANG_DIAG_DIR=$PWD/$O/stage4_focused LD_PRELOAD=$PWD/$O/tools/ptrace_any.so \
  timeout 1500 python3 -m rar_sim_bringup.stability_probe nav2 --n 20 --run-prefix s4_start --out $O/stage4_focused --domain-id 198 --up 1
echo "=== $(date +%T) watchdog core + goal (final binaries)"
for m in plant smoother chain; do
  timeout 900 python3 -m rar_sim_bringup.watchdog_experiment run --mode $m --run-id s4_wd_$m --domain-id 199 --out $O/stage4_core --prereg results/task6_1/PREREGISTRATION.md 2>&1 | tail -2
done
timeout 900 python3 -m rar_sim_bringup.nav2_experiment --mode goal --run-id s4_goal --domain-id 199 --out $O/stage4_core --prereg results/task6/PREREGISTRATION.md 2>&1 | tail -2
for i in 1 2 3; do
  echo "=== $(date +%T) full suite $i"
  date -Is > $O/suite${i}_start.txt
  colcon test --packages-select rar_gz_watchdog rar_sim_bringup --event-handlers console_direct+ > $O/colcon_test_task6_2_run$i.log 2>&1
  colcon test-result --verbose > $O/colcon_test_result_task6_2_run$i.txt 2>&1; echo "test-result exit $?" >> $O/colcon_test_result_task6_2_run$i.txt
  date -Is > $O/suite${i}_end.txt
  grep -E '^Summary|test-result exit' $O/colcon_test_result_task6_2_run$i.txt
  B=$(ls -dt /tmp/pytest-of-$USER/pytest-[0-9]*/ | head -1); echo "pytest tmp: $B" >> $O/colcon_test_result_task6_2_run$i.txt
  if ! grep -q 'test-result exit 0' $O/colcon_test_result_task6_2_run$i.txt; then mkdir -p $O/suite_run${i}_failures && cp -rp $B $O/suite_run${i}_failures/; fi
  pgrep -af '^gz sim|ros2 launch|nav2_|parameter_bridge' | grep -v pgrep > $O/suite${i}_leftovers.txt || true
done
date -Is > $O/stage4_end.txt
echo "=== $(date +%T) stage 4 done"

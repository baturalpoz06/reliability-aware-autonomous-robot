#!/usr/bin/env bash
# Task 8.2 §5.7: the complete colcon test suite twice on identical source; every result kept, nothing retried.
source /opt/ros/jazzy/setup.bash
source install/setup.bash
set -u
OUT=results/task8_2/suite
if [ -e "$OUT/suite_run1.log" ]; then echo "refusing to overwrite $OUT" >&2; exit 2; fi
mkdir -p $OUT
ident() { python3 -c "import json; from rar_sim_bringup.provenance import source_identity as s; print(json.dumps(s()))"; }
for k in 1 2; do
  ident > $OUT/source_identity_run${k}_start.json
  echo "start $(date -Iseconds) load $(cat /proc/loadavg)" > $OUT/suite_run${k}_times.txt
  colcon test --packages-select rar_gz_watchdog rar_sim_bringup --event-handlers console_direct+ > $OUT/suite_run${k}.log 2>&1
  echo "colcon test exit=$?" >> $OUT/suite_run${k}_times.txt
  colcon test-result --verbose > $OUT/colcon_test_result_run${k}.txt 2>&1
  rc=$?
  echo "colcon test-result exit=$rc" >> $OUT/suite_run${k}_times.txt
  # keep the evidence of failing simulation tests (pytest tmp_path) before the next run can rotate it away
  if [ $rc -ne 0 ]; then cp -r "$(ls -td /tmp/pytest-of-$USER/pytest-* | head -1)" $OUT/pytest_tmp_run${k}; fi
  echo "end $(date -Iseconds) load $(cat /proc/loadavg)" >> $OUT/suite_run${k}_times.txt
  mkdir -p $OUT/junit_run${k}
  cp build/rar_sim_bringup/pytest.xml $OUT/junit_run${k}/ 2>/dev/null
  cp -r build/rar_gz_watchdog/test_results $OUT/junit_run${k}/rar_gz_watchdog 2>/dev/null
  pgrep -af 'gz sim|ros2 launch|nav2|rar_' | grep -v pgrep > $OUT/leftovers_run${k}.txt
  ident > $OUT/source_identity_run${k}_end.json
done

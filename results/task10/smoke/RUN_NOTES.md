# Task 10A smoke runs (append-only)

- **t10s_01 (2026-10-29, failed, no functional data):** the demo launch file aborted ("Expected a non-empty
  sequence, with items of uniform type"): launch_ros parsed the JSON schedule string as YAML. The monitors and injectors
  never started. The recorder then crashed on a graph query for an undiscovered node (NodeNameNonExistentError); its
  finally block stopped both launches. No leftover process or world file. Logs kept: launch_sim_t10s_01.log,
  launch_demo_t10s_01.log, ../smoke_t10s_01_console.txt.
- Fixes before t10s_02: schedule passed as ParameterValue(..., value_type=str); recorder graph probe made non-fatal;
  both Python nodes ignore a second SIGINT/SIGTERM during cleanup (a Gazebo-free launch check had shown tracebacks and
  exit -2 on the double SIGINT; after the fix all five nodes "finished cleanly"). SMOKE_EXPECTATIONS.md unchanged.
- 2026-10-30 (after the verification review, no new simulation run): t10s_02 re-analysed with analysis v2 (adds the cross-sensor independence check) into t10s_02_reanalysis.json; t10s_02.json unchanged. Source changed after t10s_02 (CLOCK_STALLED, resolved-topic check, faulted monitor on /rar_fault/diagnostics); verified without Gazebo in ../final_source_r2/.

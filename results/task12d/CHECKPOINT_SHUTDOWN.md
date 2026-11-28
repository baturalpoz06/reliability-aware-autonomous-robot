# Campaign checkpoint before host shutdown (2026-11-26, 16:11:40 local)
- The campaign halted gracefully via STOP after the current run finished ("stopped by operator"). `state.json`: 84/150
  completed (83 valid, 1 infrastructure_failure `R3_M1_P_r02`). All 84 run manifests verify, and every run directory
  has a checkpoint row.
- **Next pending run:** order 84, `R1_M1_P_r02`, block 2 (blocks 0–1 complete).
- **Fingerprints:** plan sha256 `941a8fcebb70fcdf…` (matches the frozen plan); source freeze
  `results/task12d_0/FROZEN_SOURCE.json` (src `64daa024…`).
- **Orphan process found and ended:** PID 183817, the Task 12C.3 R1_M1_P harness, hung for about 4 h and orphaned
  when the outer `timeout` killed its `ros2 run` wrapper. It was ended with SIGKILL (no cleanup code ran) and the 12C.3
  run directory is unchanged. The argv conflict guard does not list `rar_benchmark` itself, so it missed this process
  (defect; fix in a later authorized task). Campaign run order 47 (`R1_M2_B_r01`, the only run on domain 147) passed
  its graph gate, with no foreign publishers and the usual `/scan` subscribers.
- **Resume:** remove `campaign/STOP`, then run the same start command; attempted runs are never repeated.

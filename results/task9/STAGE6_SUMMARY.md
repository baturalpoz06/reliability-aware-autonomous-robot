## Final trials (results/task9/final2)

| run | cell | ready s | stop | stop s | gz gone s | C7 | escalation lines | C1 | leftovers | worlds | shutdown_ok / gate |
|---|---|---|---|---|---|---|---|---|---|---|---|
| t9f2_m0_01 | M0 | 2.4 | sigint | 0.66 | 0.522 | False | 0 | False | 0 | 0 |  |
| t9f2_m0_02 | M0 | 2.4 | sigint | 0.67 | 0.523 | False | 0 | False | 0 | 0 |  |
| t9f2_m0_03 | M0 | 2.4 | sigint | 0.67 | 0.525 | False | 0 | False | 0 | 0 |  |
| t9f2_m0_04 | M0 | 2.4 | sigint | 0.66 | 0.525 | False | 0 | False | 0 | 0 |  |
| t9f2_m0_05 | M0 | 2.4 | sigint | 0.69 | 0.545 | False | 0 | False | 0 | 0 |  |
| t9f2_m0_06 | M0 | 2.4 | sigint | 0.66 | 0.522 | False | 0 | False | 0 | 0 |  |
| t9f2_m0_07 | M0 | 2.4 | sigint | 0.67 | 0.524 | False | 0 | False | 0 | 0 |  |
| t9f2_m0_08 | M0 | 2.4 | sigint | 0.67 | 0.524 | False | 0 | False | 0 | 0 |  |
| t9f2_m0_09 | M0 | 2.4 | sigint | 0.67 | 0.524 | False | 0 | False | 0 | 0 |  |
| t9f2_m0_10 | M0 | 2.4 | sigint | 0.67 | 0.525 | False | 0 | False | 0 | 0 |  |
| t9f2_m1_01 | M1 | 1.6 | sigint | 1.0 | 0.571 | False | 0 | False | 0 | 0 |  |
| t9f2_m1_02 | M1 | 1.6 | sigint | 0.98 | 0.575 | False | 0 | False | 0 | 0 |  |
| t9f2_m1_03 | M1 | 1.6 | sigint | 1.0 | 0.644 | False | 0 | False | 0 | 0 |  |
| t9f2_m1_04 | M1 | 1.6 | sigint | 0.98 | 0.572 | False | 0 | False | 0 | 0 |  |
| t9f2_m1_05 | M1 | 1.6 | sigint | 1.02 | 0.581 | False | 0 | False | 0 | 0 |  |
| t9f2_m1_06 | M1 | 1.4 | sigint | 0.98 | 0.629 | False | 0 | False | 0 | 0 |  |
| t9f2_m1_07 | M1 | 1.4 | sigint | 1.0 | 0.634 | False | 0 | False | 0 | 0 |  |
| t9f2_m1_08 | M1 | 1.6 | sigint | 0.97 | 0.566 | False | 0 | False | 0 | 0 |  |
| t9f2_m1_09 | M1 | 1.4 | sigint | 0.97 | 0.556 | False | 0 | False | 0 | 0 |  |
| t9f2_m1_10 | M1 | 1.6 | sigint | 1.0 | 0.635 | False | 0 | False | 0 | 0 |  |
| t9f2_m2_01 | M2 | 8.4 | sigint | 2.05 | 0.626 | False | 0 | False | 0 | 0 |  |
| t9f2_m2_02 | M2 | 8.0 | sigint | 2.03 | 0.615 | False | 0 | False | 0 | 0 |  |
| t9f2_m2_03 | M2 | 8.2 | sigint | 2.05 | 0.616 | False | 0 | False | 0 | 0 |  |
| t9f2_m2_04 | M2 | 8.2 | sigint | 2.02 | 0.632 | False | 0 | False | 0 | 0 |  |
| t9f2_m2_05 | M2 | 8.0 | sigint | 2.03 | 0.617 | False | 0 | False | 0 | 0 |  |
| t9f2_m2_06 | M2 | 8.4 | sigint | 1.99 | 0.603 | False | 0 | False | 0 | 0 |  |
| t9f2_m2_07 | M2 | 8.2 | sigint | 2.26 | 0.631 | False | 0 | False | 0 | 0 |  |
| t9f2_m2_08 | M2 | 8.2 | sigint | 1.4 | 0.623 | False | 0 | False | 0 | 0 |  |
| t9f2_m2_09 | M2 | 8.2 | sigint | 1.4 | 0.591 | False | 0 | False | 0 | 0 |  |
| t9f2_m2_10 | M2 | 8.4 | sigint | 2.06 | 0.628 | False | 0 | False | 0 | 0 |  |
| t9f2_m5_heldout83 | M5 | None | sigint | 1.85 | None | False | 0 | False | [] | 0 | True / True |
| t9f2_m5_rotate | M5 | None | sigint | 1.67 | None | False | 0 | False | [] | 0 | True / True |
| t9f2_m5_turn | M5 | None | sigint | 1.27 | None | False | 0 | False | [] | 0 | True / True |

graceful (C7 no, no escalation, stop sigint, no leftovers/worlds): 33 of 33; C7 0; C1 0

## Full suites (results/task9/suite)

{
 "run": 1,
 "summary": [
  "193",
  "0",
  "1",
  "0"
 ],
 "failed": [],
 "launch_logs": 19,
 "logs_with_escalation": [
  "pytest_tmp_run1/test_defective_watchdog_fails_4/launch_pytest_wd_failclosed_aliased_topics.log"
 ],
 "c1_logs": 0,
 "deliberate_kill_tests_note": "non-SIGINT exits in failure-injection tests are the injected kills (collision_monitor, velocity_smoother, parameter_bridge) and the Task 6.2 fix-c lifecycle_manager kill (C4, forced, reported separately)",
 "gz_stop_records": 19,
 "c7": 1,
 "stop_results": {
  "escalated": 1,
  "sigint": 18
 },
 "unexpected_died": [
  [
   "pytest_tmp_run1/test_defective_watchdog_fails_4/launch_pytest_wd_failclosed_aliased_topics.log",
   -9,
   "gz"
  ],
  [
   "pytest_tmp_run1/test_nav2_collision_monitor_cr0/launch_pytest_wd_chain.log",
   -9,
   "collision_monitor"
  ],
  [
   "pytest_tmp_run1/test_nav2_collision_monitor_cr0/launch_pytest_wd_chain.log",
   -9,
   "lifecycle_manager"
  ],
  [
   "pytest_tmp_run1/test_nav2_velocity_smoother_cr0/launch_pytest_wd_smoother.log",
   -9,
   "lifecycle_manager"
  ],
  [
   "pytest_tmp_run1/test_nav2_velocity_smoother_cr0/launch_pytest_wd_smoother.log",
   -9,
   "velocity_smoother"
  ],
  [
   "pytest_tmp_run1/test_plant_stale_command_stops0/launch_pytest_wd_plant.log",
   -9,
   "parameter_bridge"
  ]
 ],
 "leftovers": "",
 "world_files": "",
 "fingerprints": [
  "2afd6885e533"
 ]
}
{
 "run": 2,
 "summary": [
  "193",
  "0",
  "0",
  "0"
 ],
 "failed": [],
 "launch_logs": 19,
 "logs_with_escalation": [],
 "c1_logs": 0,
 "deliberate_kill_tests_note": "non-SIGINT exits in failure-injection tests are the injected kills (collision_monitor, velocity_smoother, parameter_bridge) and the Task 6.2 fix-c lifecycle_manager kill (C4, forced, reported separately)",
 "gz_stop_records": 19,
 "c7": 0,
 "stop_results": {
  "sigint": 19
 },
 "unexpected_died": [
  [
   "pytest_tmp_run2/test_nav2_collision_monitor_cr0/launch_pytest_wd_chain.log",
   -9,
   "collision_monitor"
  ],
  [
   "pytest_tmp_run2/test_nav2_collision_monitor_cr0/launch_pytest_wd_chain.log",
   -9,
   "lifecycle_manager"
  ],
  [
   "pytest_tmp_run2/test_nav2_velocity_smoother_cr0/launch_pytest_wd_smoother.log",
   -9,
   "lifecycle_manager"
  ],
  [
   "pytest_tmp_run2/test_nav2_velocity_smoother_cr0/launch_pytest_wd_smoother.log",
   -9,
   "velocity_smoother"
  ],
  [
   "pytest_tmp_run2/test_plant_stale_command_stops0/launch_pytest_wd_plant.log",
   -9,
   "parameter_bridge"
  ]
 ],
 "leftovers": "",
 "world_files": "",
 "fingerprints": [
  "2afd6885e533"
 ]
}
{
 "run": 3,
 "summary": [
  "193",
  "0",
  "0",
  "0"
 ],
 "failed": [],
 "launch_logs": 19,
 "logs_with_escalation": [],
 "c1_logs": 0,
 "deliberate_kill_tests_note": "non-SIGINT exits in failure-injection tests are the injected kills (collision_monitor, velocity_smoother, parameter_bridge) and the Task 6.2 fix-c lifecycle_manager kill (C4, forced, reported separately)",
 "gz_stop_records": 19,
 "c7": 0,
 "stop_results": {
  "sigint": 19
 },
 "unexpected_died": [
  [
   "pytest_tmp_run3/test_nav2_collision_monitor_cr0/launch_pytest_wd_chain.log",
   -9,
   "collision_monitor"
  ],
  [
   "pytest_tmp_run3/test_nav2_collision_monitor_cr0/launch_pytest_wd_chain.log",
   -9,
   "lifecycle_manager"
  ],
  [
   "pytest_tmp_run3/test_nav2_velocity_smoother_cr0/launch_pytest_wd_smoother.log",
   -9,
   "lifecycle_manager"
  ],
  [
   "pytest_tmp_run3/test_nav2_velocity_smoother_cr0/launch_pytest_wd_smoother.log",
   -9,
   "velocity_smoother"
  ],
  [
   "pytest_tmp_run3/test_plant_stale_command_stops0/launch_pytest_wd_plant.log",
   -9,
   "parameter_bridge"
  ]
 ],
 "leftovers": "",
 "world_files": "",
 "fingerprints": [
  "2afd6885e533"
 ]
}

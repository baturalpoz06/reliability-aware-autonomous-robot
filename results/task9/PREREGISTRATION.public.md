> **Publication-safe copy of results/task9/PREREGISTRATION.md (prepared for publication, 2026-11-28). Names of local development tools and review roles were replaced by neutral descriptions, local paths were shortened and lines about local development-tool files were omitted; scientific content, data and decisions are unchanged. Original SHA-256 604e77c9b4affa4763e731ed7e5e09a1d81a488690c331c0ecfaa6867c27aa9b, kept in the local evidence archive.**

# Task 9 pre-registration: Gazebo / Nav2 shutdown investigation

Written 2026-10-29 before any Task 9 measurement. Baseline commit `85f1fed0`, source fingerprint `a5d965e09e76`
(56 files under `src/`). Simulation only. Edits after the first measurement are appended as dated amendments at the
end of this file and never rewrite the text above them; the SHA-256 of every version is logged in `prereg_hash_log.txt`.

## 1. Failure classes (from Stage 1 evidence review; see `stage1_evidence.md`)

| ID | Class | Status at registration |
|---|---|---|
| C1 | Harness reports Gazebo "exited" after the `/server_control` stop (leader not running or a zombie), but `ros2 launch` logs the gz exit only after the harness SIGINT | observed in 21 of 76 Task 8.2/8.3 suite launch logs; mechanism unknown |
| C2 | gz escalated by `ros2 launch` (SIGINT → SIGTERM → SIGKILL) | 4 of 76 suite launches, all inside the C1 subset; mechanism unknown |
| C3 | `ros2 launch` itself stays alive after every child finished, until the harness SIGTERM; world file left | Task 6.2 `s4_start_01`, Task 8.1 `pillar_rot_42`, Task 8.2 suite run 1 cm; mechanism unknown |
| C4 | Nav2 `lifecycle_manager_navigation` deadlock after a deliberately killed managed node (upstream, gdb evidence) | established in Task 6.2; failure-injection only; out of scope for a fix |
| C5 | Fast DDS shared-memory send stall during entity destruction at shutdown | 5 gdb captures in Task 6.2; trigger unknown |
| C6 | SIGSEGV of `opennav_docking` / `waypoint_follower` at shutdown | 2 occurrences; no backtrace |
| C7 | gz-sim teardown hang: `Server::~Server → SensorsPrivate::Stop() → join()` (service-stop path) | 1 gdb capture (Task 6.2) and 4 symptoms (Task 6.7); cause unknown |
| C8 | gz-sim SIGINT handler runs teardown in signal context and deadlocks in malloc (signal path) | 1 gdb capture (Task 6.2); upstream |

Classes are not assumed to share a cause. Each Task 9 run is classified against all of them; a run may carry several.

## 2. Definitions (fixed before measurement)

- **Experiment process:** a process whose environment contains this run's unique `GZ_PARTITION`, or a member of the
  run's process group. Only such processes may be signalled by Task 9 code. No system-wide cleanup.
- **Gazebo exited:** the gz server PID no longer exists in `/proc` (fully reaped). A thread-group leader in state `Z`
  while other threads of the process remain is **not** an exit.
- **Graceful shutdown of a run** (all required):
  1. Gazebo exits through `/server_control` (`stop: true`), not through a signal.
  2. Every other launched process exits after at most the harness SIGINT (one SIGINT per process; the SIGINT forwarded
     by `ros2 launch` is part of normal launch behaviour and is recorded).
  3. No SIGTERM or SIGKILL is sent to any experiment process by `ros2 launch` or by the harness (no `escalating to`
     line; harness stop result not `sigterm`/`sigkill`/`still_alive`).
  4. `ros2 launch` itself exits by itself.
  5. No unexpected process exit (non-zero code or signal) except deliberately injected kills.
  6. Nothing left afterwards: process group gone, no process carrying the run's `GZ_PARTITION`, no new
     `/tmp/rar_world_*.sdf`.
- **Forced termination:** any SIGTERM or SIGKILL to an experiment process (by launch or harness), and the Task 6.2
  fix-c manager kill. Every forced termination is a **failure** of the graceful criterion, reported with its latency.
  The fix-c kill is reported separately as deliberate failure-injection cleanup (C4), never as graceful.
- **Shutdown latency:** wall time from the start of the harness stop to the moment the process group is gone.
  Acceptable graceful latency: ≤ 10 s for `sim_headless`, ≤ 15 s for `nav2_headless` (both inside the existing
  15 s harness SIGINT window). A run that meets every graceful condition but exceeds the bound is reported as
  **slow**, not graceful.
- **Temporary resources:** new `/tmp/rar_world_*.sdf` (failure); new `/dev/shm/fastrtps_*` files (recorded,
  informational: Fast DDS may leave segments after forced kills).
- **Actuator safety during shutdown:** the plant (Gazebo, which contains the actuator-side watchdog) must never keep
  running without the watchdog while command sources are being stopped. The existing order (Gazebo stopped first,
  physics halted, then the ROS processes) is kept unless evidence shows it is unsafe. Any change of order must keep
  the watchdog's zero-command fallback in force until physics stops. No watchdog parameter, footprint, map,
  controller, threshold or test criterion is changed.

## 3. Stage 3 (diagnostic reproduction, exploratory)

Run IDs `t9d_*`, domain IDs 200–212. Not acceptance evidence. Matrix:

| Cell | Configuration |
|---|---|
| M0 | gz server only, started directly (no `ros2 launch`) on the generated world |
| M1 | `sim_headless` (gz, bridge, robot_state_publisher, spawn) |
| M2 | `nav2_headless` normal start/stop |
| M3 | watchdog and collision-monitor tests (via the existing test functions or experiments) |
| M4 | Week 1 start-up and wheel-separation regressions |
| M5 | representative Task 8.3 navigation scenarios |

Per shutdown, an external sampler (every 50 ms from stop start until the group is gone) records: PIDs, PGIDs,
per-process state, gz per-thread `comm`/state/`wchan`, time of every new launch-log line, signal timeline from the
harness and from the launch log, gz service reply and its timing, leftovers. Backtraces only where ptrace is
permitted (Task 6.2 diagnostic shim, `LD_PRELOAD` inline, never exported), and runs with the shim are marked.

## 4. Fix rules

- Smallest project-local change that addresses an **identified** mechanism. No timeout increase as a fix; no
  unconditional SIGKILL; no suppression of failing assertions. A bounded last-resort SIGKILL may stay and is always
  recorded as a failure.
- A workaround that improves numbers without an evidenced mechanism is labelled **containment**, not a root-cause fix.
- Upstream defects (ROS 2, Nav2, Fast DDS, gz-sim) are documented, not patched; `/opt/ros` is not modified.

## 5. Final validation (Stage 6, on a frozen fingerprint recorded before and after)

1. **Targeted shutdown trials:** at least 30 bounded trials across M0–M2 (≥ 10 each) plus M5 representative scenarios
   (≥ 3), run IDs `t9f_*`, domain IDs 213–231, sequential, one launch at a time, no retries. Each classified by §2.
2. **Full suite, three times** on the identical frozen source (`colcon test` as in the project instructions, then
   `colcon test-result --verbose`). For each: total, passed, failed, skipped, shutdown failures, forced terminations,
   leftover processes, fingerprint before and after.
3. **Regressions:** every watchdog, collision-monitor and command-routing test in the suite must pass.

**Decision rule.**
- *Mechanism addressed* only if (a) the root-cause evidence identifies it and (b) in the final trials no run shows that
  mechanism's signature.
- *Reliability improved* only if the final graceful-failure rate is lower than the Stage 3 baseline rate measured with
  the same sampler and the difference is significant (one-sided Fisher exact, p < 0.05). Otherwise "not demonstrated",
  even with zero failures.
- Every rate is reported with a 95 % Wilson interval. Zero failures in n trials is reported as "0 of n, upper bound
  ≈ 3/n", not as "fixed".
- Failed runs are kept and counted. A suite is "green" only if `colcon test-result` reports zero failures and errors.

## Amendment 1 (2026-10-29, written after Stage 3 batch `t9d_m1b` runs 1–37 and before any A/B run)

Disclosed context: one C7 event (`t9d_m1b_10`) was captured before any signal (main thread in `Server::~Server →
join`, runner thread in `SensorsPrivate::Stop → join`, five threads at `Barrier::Wait`), and external third-party
reports (ros_gz #1011/#1012, yahboom_rosmaster PR #50, gz-sim #2740) describe a Sensors-stop / server-destruction
race and a pause-before-stop mitigation. These are hypotheses, not evidence for this system.

**A/B test (exploratory-confirmatory, Stage 3, run IDs `t9d_ab_*`, domain 203):** cell M1, 120 runs, arms strictly
alternating (odd run numbers `pause`: `/world/default/control {pause: true}` with a 5 s bound before the unchanged
`SimSession.stop`; even run numbers `control`: unchanged stop), sequential, same sampler, no shim, no retries.
- Primary outcome per run: **C7 signature** = service reply `data: true` and the gz PID still present 10 s later
  (`gz_stop.exited` false).
- Secondary: any escalation line, stop wall time, pause reply and duration, leftovers.
- Decision: the pause step is adopted into `SimSession.stop` only if C7 is less frequent in the `pause` arm with
  one-sided Fisher exact p < 0.05. Otherwise it is not adopted, and the result is reported as is. Adoption would be
  labelled **containment of an upstream race** unless the mechanism is shown, not a root-cause fix.
- If the pause service itself fails or times out in any run, that run counts as a C7 failure for the `pause` arm.

## Amendment 2 (2026-10-29, after the A/B result and the Gazebo safety review report, before the run below)

A/B result (Amendment 1): C7 in 1/60 `pause` vs 2/60 `control`, one-sided Fisher p = 0.5: the pause step is **not
adopted**. The Gazebo safety review noted that no Task 9 run excluded the project's watchdog plugin from C7.

**Plugin exclusion test (Stage 3, run IDs `t9d_nowd_*`, domain 206):** cell M1 with the no-watchdog model
`turtlebot3_waffle_imu_sep288.sdf.xacro` (same sensors and DiffDrive, no `rar_cmd_vel_watchdog`), 100 runs, same
sampler and stall capture (shim on), on the unchanged baseline source, no retries.
- Decision: if **at least one** run shows the C7 signature with the same stack/thread signature, the watchdog plugin
  is **excluded as a necessary condition** for C7. If 0/100, the test is inconclusive (one-sided Fisher vs 4/103 is
  not expected to reach p < 0.05) and plugin involvement stays "not excluded".
- The stall capture also records two `/stats` sim-time samples 1 s apart (does physics still step during C7?).

## Amendment 3 (2026-10-29, after the Nav2 lifecycle review report, before any `t9r` run)

Hypothesis H-KI (auditor, supported by code reading): `ros2 launch` keeps Python's default SIGINT handler (launch only
uses `signal.set_wakeup_fd`), so the harness SIGINT can raise `KeyboardInterrupt` inside whatever asyncio task is
executing; asyncio's `Task.__step` records it and re-raises, `LaunchService.run` swallows it. If the task is an
`ExecuteProcess.__execute_process` that is just handling its child's exit, `__cleanup` never runs: escalation timers
stay armed (escalation lines without any signal: Task 8.3 `startup_0`) and launch never becomes idle (C3). The
coincidence is made likely by the harness's premature "gz exited" (C1): it signals at the moment gz's exit is reaped.

**Micro-experiment (`results/task9/tools/launch_race.py`, run IDs `t9r_*`):** a real `ros2 launch` with one `sleep 1`
child and an `OnShutdown` marker; group SIGINT at a uniformly random offset in [-50, +50] ms around the child's
expected exit; 150 runs, seed 9, sequential, no Gazebo, run only when no simulation is running.
- Outcome: **stuck** = launch alive 5 s after the SIGINT. Also: marker written, child exit logged, escalation lines.
- H-KI is **supported** if stuck runs occur and concentrate where the child's exit lies within a few ms of the SIGINT,
  with the child's exit not logged. **Control:** SIGINT ≥ 20 ms after the child is gone (offsets above the window
  edge) should never be stuck. If no run is stuck, H-KI is not supported by this experiment (it is not refuted
  either, because the window may be narrower than the sampling).

## Amendment 4 (2026-10-29, before freezing the source and before any `t9f` run)

Stage 3 outcomes that shape the final validation (details in the Task 9 report):
- C7 is reproduced in M1 at 4/103 (watchdog model, unchanged stop) and 5/100 with the **no-watchdog** model (plugin
  excluded as a necessary condition, Amendment 2); 0/28 in M0 (gz only, no robot, up ~30 s). Pause before stop: not
  adopted (Amendment 1). No project-local cause of C7 was found; it is classified as upstream (gz-sim Sensors / server
  teardown), not fixed.
- Micro-experiment (Amendment 3): 0/150 stuck launches; H-KI not supported, not refuted.

**Fixes adopted (Stage 5), all in the harness, none in the robot, Nav2, watchdog or criteria:**
- F1 `sim_process._running`: a zombie thread-group leader with other live threads counts as running (the §2
  definition of "Gazebo exited"). Evidence: 113/158 graceful M1 stops declared gz exited 47 ms (median) before it was
  gone; 22/158 had launch log the gz exit after the harness SIGINT (C1).
- F3 `SimSession.stop`: returns `escalated` (not `sigint`) when the launch log written during the stop contains an
  escalation or a SIGTERM/SIGKILL sent by launch; lines kept in `SimSession.escalations`. Evidence: C7 runs ended by
  launch's SIGKILL were reported `sigint` (`t9d_m1b_10`, `t9d_ab_68/79/96`), which `test_sim_smoke::test_8` accepts.
- Recording only: Week 1 harnesses (`baseline_experiments`, `wheel_separation_ab`) now store `gz_stop` and
  `launch_escalations`.
- Expected effect: C1 removed by construction; C7 unchanged (it occurs before any signal) but now always classified as
  a forced termination. No reliability improvement for C7 is claimed or expected.

**Final validation (frozen fingerprint recorded before and after, `results/task9/run_final.sh` and `run_suites.sh`):**
- Trials `t9f_*`: M0 ×10 (domain 213; readiness marker now `Server control service`, up 3 s), M1 ×10 (214), M2 ×10
  (215), M5 Task 8.3 scenarios `turn`, `heldout83`, `rotate` via `rar_nav2_experiment` (216–218). 33 trials.
- Full suite ×3. Shutdown outcomes of every simulation test are counted from the copied pytest directories.
- Pre-declared expectations: C1 signature (launch logs the gz exit after SIGINT while the harness said gz had exited)
  = 0 in all trials; any C7 event = forced termination, reported as a failure of the graceful criterion with its
  latency; with C7 at ~4–5 % per gz launch and ~15 gz launches per suite, a fully green suite is not guaranteed and is
  not a target.

## Amendment 5 (2026-10-29, after the aborted final attempt 1, before any `t9f2` run)

Final attempt 1 (`results/task9/final/`, run IDs `t9f_*`) was stopped by the operator after one complete M0 run: the M0
readiness line was not in the directly started gz server's log although gz ran (`final/ABORTED_ATTEMPT_1.txt`). It
is preserved unchanged and is not part of the final count. Change, evidence code only (outside the source
fingerprint): M0 readiness is now a received `/stats` message (validated in diagnostic run `t9d_m0c_01`, ready 2.4 s).
The rerun uses `RAR_T9F_OUT=results/task9/final2 RAR_T9F_PFX=t9f2`, otherwise exactly the Amendment 4 plan (same
cells, counts, domains, scenarios, frozen source `2afd6885e533`), followed by the three suites.

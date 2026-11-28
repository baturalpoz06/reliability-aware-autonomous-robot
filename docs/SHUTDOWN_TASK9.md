# Gazebo / Nav2 shutdown investigation (Task 9)

Simulation infrastructure only; nothing here is a real-world safety statement. Evidence: `results/task9/`
(pre-registration with Amendments 1–5 and hash log, Stage 1 review, Stage 3 diagnostic runs, Stage 6 final runs,
tools). Labels: **established** (reproduced and explained by captured evidence), **supported hypothesis**,
**unresolved**. Earlier context: `docs/STABILITY.md` (Task 6.2).

## 1. Result in one paragraph

The dominant shutdown failure is an **upstream gz-sim teardown hang (C7)**: after Gazebo acknowledges the
`/server_control` stop, its destructor blocks in `SensorsPrivate::Stop() → std::thread::join()` on a thread that has
already exited, and in every captured case it did not recover within 10 s (one further slow stop, `t9d_ab_82`, did
recover after 3.86 s, so a teardown stall is not always permanent). It occurred in 4/103 sim_headless stops with the watchdog model and 5/100 with the model
**without** the project's watchdog plugin, before any signal was sent; only SIGKILL ends it. No project-local cause
was found and it is **not fixed**. Two harness defects were found and fixed: the harness declared Gazebo "exited"
while it was still exiting (C1, 22 of 158 graceful stops then had `ros2 launch` see the exit only after the harness
SIGINT; F1 removes that still-exiting window, but the millisecond ordering of the harness SIGINT against launch's
processing of the exit is not measured), and a stop in which `ros2 launch` SIGKILLed Gazebo was reported as `sigint`, which one test accepted as a
clean shutdown. C7 remains; it is now always classified as a forced termination.

## 2. Failure classes

| ID | Class | Task 9 status |
|---|---|---|
| C1 | Harness reports gz exited while gz is still exiting; launch logs the exit after the harness SIGINT | **established; still-exiting window removed (F1)**. 22/158 graceful M1 stops before; detector 0/15 Nav2 and 0/33 final after, but it cannot resolve orderings inside one 50–65 ms sample (4 final M1 runs), so ms-level ordering versus launch is **not measured** |
| C2 | gz escalated by launch to SIGTERM/SIGKILL | **established as a consequence of C7** in every Task 9 case (10/10). One historical case (Task 8.3 `startup_0`) is reclassified, see C3 |
| C3 | `ros2 launch` alive after all children exited; OnShutdown cleanup missing | **unresolved**. Not reproduced in Task 9 (0/15 Nav2 runs with `launch --debug`, 0/150 micro-experiment runs) |
| C4 | Nav2 manager deadlock after a deliberately killed node | upstream, unchanged (Task 6.2) |
| C5 | Fast DDS SHM send stall at shutdown | not observed as an escalation in Task 9; not investigated further |
| C6 | Shutdown SIGSEGV in `waypoint_follower` / `opennav_docking` | not observed in Task 9 |
| C7 | gz-sim teardown hang after the service stop | **reproduced, characterised, upstream, not fixed** |
| C8 | gz-sim SIGINT handler deadlock in malloc (signal path) | not observed; F1 should remove one route by which a SIGINT reached a gz that was still exiting (**implemented, not verified**) |

## 3. Evidence and analysis

### 3.1 C7: gz-sim teardown hang (upstream; mechanism inside gz-sim unresolved)

- **Signature** (gdb through the Task 6.2 diagnostic shim, captured 3 s after the acknowledged stop, before any
  signal: `results/task9/stage3/m1/stall_t9d_m1b_10.txt`, `_35.txt`, `stage3/nowd/stall_t9d_nowd_*.txt`): main thread
  `runServer → Server::~Server() → std::thread::join()`; one thread in
  `libgz-sim-sensors-system.so: SensorsPrivate::Stop() → std::thread::join()` (in some captures the main thread calls
  Stop directly); five threads in `gz::sim::v8::Barrier::Wait()`; 12–13 threads in total; no project frame.
- **The joined thread no longer exists** (Gazebo safety review, checked against the sampler): the futex value in
  `pthread_join` is a TID that the sampler saw exit ~0.5 s into the stop together with the llvmpipe threads. A join on
  an exited thread normally returns at once, so this points to a defect such as a double/concurrent join or a lost
  wakeup inside the Sensors system (**hypothesis**; the binaries are stripped). External reports describe a similar
  race (ros_gz #1011/#1012, a third-party project's PR describing a double Stop event; gz-sim #2740); these are
  context, not evidence for this system.
- **Physics during the hang:** `/stats` answered in all 15 Nav2 runs before the stop (sim time 6–7 s) but gave no
  message in two samples during every no-watchdog C7 stall, consistent with the simulation loop having stopped.
- **Not the project's plugin:** 5/100 with `turtlebot3_waffle_imu_sep288.sdf.xacro` (no `rar_cmd_vel_watchdog`;
  pre-registered exclusion test, Amendment 2). **Shim:** the A/B runs (no shim) show the same symptom (acknowledged
  stop, gz still present at 10 s, ~13 threads in futex waits), but their stacks were not captured (ptrace denied
  without the shim); stack-level evidence comes only from shim runs (`m1b_10`, `m1b_35`, five `nowd` runs).
- **Not prevented by pausing the world first** (pre-registered interleaved A/B, Amendment 1): 1/60 with pause vs
  2/60 without, one-sided Fisher p = 0.5; not adopted. (Underpowered: neither benefit nor harm is shown.)
- **After C7, signals do not help:** harness SIGINT at 10 s and launch's SIGTERM at 15 s had no effect in 10/10
  events; launch's SIGKILL ended gz at ~20.4 s.
- **Not seen without the robot** (M0, world only, 0/28; readiness unconfirmed, gz up ~30 s instead of 1.5–8 s,
  stdout straight to a file): consistent with the rendering sensors being involved, but confounded by the longer
  up-time, and 0/28 at a ~4 % rate excludes nothing (P ≈ 0.3). M0 deviations, all preserved
  (`results/task9/stage3/m0/INVALID_RUNS.txt`, `M0_CLASSIFICATION.txt`): `t9d_m0_01..06` invalid (probe lacked
  `GZ_SIM_RESOURCE_PATH`), `t9d_m0_07` interrupted by the operator, `t9d_m0b_29` killed by the operator's outer timeout;
  the first explanation of the missing readiness line was wrong and was corrected by appending.

| Stage 3 set | n | C7 | Wilson 95 % |
|---|---|---|---|
| M1 watchdog model, unchanged stop | 103 | 4 | 1.5–9.6 % |
| M1 pause before stop | 60 | 1 | 0.3–8.9 % |
| M1 no-watchdog model | 100 | 5 | 2.2–11.2 % |
| M0 gz only, no robot | 28 | 0 | 0–12.1 % |
| M2 Nav2 (fixed harness) | 15 | 0 | 0–20.4 % |

### 3.2 C1: premature "gz exited" (established, harness defect, fixed)

`sim_process._running` looked only at the thread-group leader. At the end of every service stop the gz leader is a
zombie for ~50–100 ms while its last threads exit. The harness then sent the group SIGINT immediately, and launch,
whose `PidfdChildWatcher` only fires when the whole thread group is gone, still saw gz as running and forwarded its
own SIGINT to it. Measured (sampler, 50 ms): in 113/158 graceful M1 stops the harness declared exit 47 ms (median),
103 ms (max) before the process was gone; in 22/158 launch logged the gz exit after the harness SIGINT. This is the
"gz alive at SIGINT" pattern of 21/76 Task 8.2/8.3 suite launches (Stage 1). It was not itself a failure, but it sent
signals into an exiting gz (the C8 route) and made a gz exit coincide with launch's SIGINT handling (see C3).

### 3.3 C3 and Task 8.3 `startup_0` (unresolved; one supported hypothesis)

- `startup_0` (Task 8.3 suite run 1) is **reclassified**: launch printed the gz escalation lines but never "sending
  signal" for gz and never logged the gz exit; launch drops signal events for a process whose exit future is already
  done, so gz had already exited and been reaped. The escalation text comes from timers that `__cleanup` never
  cancelled: the gz-1 process task died between its exit and its cleanup (Nav2 lifecycle review, code reading). It
  is not a gz hang.
- **Supported hypothesis H-KI:** `ros2 launch` keeps Python's default SIGINT handler (launch uses only
  `set_wakeup_fd`), so the harness SIGINT can raise `KeyboardInterrupt` inside the task that is handling a child's
  exit; asyncio records it and re-raises, `LaunchService.run` swallows it, the task's cleanup never runs and launch
  never becomes idle. This fits `startup_0` and the lingering launches, and C1 made the needed coincidence (gz exit at
  the SIGINT) frequent.
- **Micro-experiment** (Amendment 3, `results/task9/stage3/race/`): 150 real `ros2 launch` runs with SIGINT within
  ±50 ms of a child's exit: **0 stuck**; only 8 runs put the child's own exit within 5 ms before the SIGINT, so the
  window was barely sampled. H-KI is neither supported nor refuted by it.
- Nav2 with `launch --debug` after F1: 0/15 lingering.

## 4. Changes (harness only; no robot, Nav2, watchdog, footprint, map, controller or criterion change)

| Change | File | Effect |
|---|---|---|
| F1 | `sim_process._running` | A zombie leader with other live threads counts as running; SIGINT is sent only after gz is gone from `/proc`. Removes the still-exiting window (the C1 detector found 0/15 Nav2 and 0/33 final; see the resolution caveat in §2) |
| F3 | `SimSession.stop`, `launch_escalations` | Returns `escalated` (not `sigint`) when launch escalated or sent SIGTERM/SIGKILL during the stop; lines in `SimSession.escalations`. Every `stop_result == 'sigint'` assertion now fails closed on a forced kill |
| record | `baseline_experiments.py`, `wheel_separation_ab.py` | Week 1 results now store `gz_stop` and `launch_escalations` |
| tests | `test/test_sim_process.py` | Zombie-leader classification; escalation reporting and its log offset |

Not changed on purpose: no timeout was increased; no SIGKILL was added (both auditors: keep launch's escalation, a
recorded failure); the pause step was not adopted; the double SIGINT (group plus launch's forwarded one) was left as
is (no evidence that it matters; changing it would need its own A/B).

## 5. Final validation (frozen source `2afd6885e533`, recorded before and after)

**Attempt 1 aborted** (`results/task9/final/ABORTED_ATTEMPT_1.txt`): the M0 readiness line did not reach the log of a
directly started gz server, so runs would have waited 90 s; stopped after one run, preserved, not counted. M0
readiness was changed to a received `/stats` message (Amendment 5) and the series was rerun into
`results/task9/final2/` with IDs `t9f2_*`.

**Targeted trials** (`results/task9/final2/SUMMARY.md`, 33 runs, sequential, no retries):

| Cell | n | Graceful (§2) | Stop wall time | C7 | C1 | Leftovers / world files |
|---|---|---|---|---|---|---|
| M0 gz only | 10 | 10 | 0.66–0.69 s | 0 | 0 | 0 / 0 |
| M1 sim_headless | 10 | 10 | 0.97–1.02 s | 0 | 0 | 0 / 0 |
| M2 nav2_headless | 10 | 10 | 1.40–2.26 s | 0 | 0 | 0 / 0 |
| M5 Task 8.3 `turn`, `heldout83`, `rotate` | 3 | 3 (gates passed, `shutdown_ok` true) | 1.27–1.85 s | 0 | 0 | 0 / 0 |

- C1 detector: 0/33 (and 0/15 in the diagnostic Nav2 runs, which ran with F1 before Amendment 4 was written and are
  diagnostic, not confirmatory), against 22/158 graceful M1 stops with the old harness. The still-exiting window is
  gone, but the harness SIGINT still follows gz's disappearance by 0–65 ms, and in 4 final M1 runs the gz exit and the
  SIGINT fall in the same sample, so the ms-level ordering versus launch is not measured.
- C7: 0/33. At the Stage 3 rate (~4 %) the chance of 0/33 is ~26 %, so this is **not** evidence that C7 is gone.
  Graceful-failure rate 0/33 vs 4/103 in Stage 3: one-sided Fisher p = 0.32, so by the pre-registered rule a
  **reliability improvement is not demonstrated**.

**Full suites** (`results/task9/suite/`, three consecutive runs, 09:47–10:23 UTC, identical source, no retries;
shutdown outcomes from the copied pytest directories of every simulation test, `results/task9/STAGE6_SUMMARY.md`):

| Run | `colcon test-result` | gz launches with `gz_stop` | Graceful gz service stops | Forced terminations | C1 | Leftover processes / world files | Fingerprint start = end |
|---|---|---|---|---|---|---|---|
| 1 | 193 tests, 0 errors, **1 failure**, 0 skipped | 19 | 18 | 1 C7 (gz SIGTERM then SIGKILL by launch, ~20 s) + 2 deliberate fix-c manager kills | 0 | none / none | `2afd6885e533` |
| 2 | 193 tests, 0 errors, 0 failures, 0 skipped | 19 | 19 | 2 deliberate fix-c manager kills | 0 | none / none | `2afd6885e533` |
| 3 | 193 tests, 0 errors, 0 failures, 0 skipped | 19 | 19 | 2 deliberate fix-c manager kills | 0 | none / none | `2afd6885e533` |

- The one failure is `test_watchdog_sim::test_defective_watchdog_fails_closed[aliased_topics]`: all its safety checks
  (F0–F4, O3) passed; it failed only its shutdown assertion because gz hit C7 (reply `data: true`, still present at
  10.09 s, then launch's SIGTERM and SIGKILL, exit −9). The harness reported `escalated`; before F3 the same stop
  would have been reported `sigint`.
- 193 = the 191 Task 8.3 tests plus the 2 new unit tests. Every watchdog, collision-monitor and command-routing test
  passed in all three runs except that shutdown assertion in run 1, so the pre-registered regression requirement
  (§5.3) is **not met in run 1** and met in runs 2 and 3.
- The fix-c `lifecycle_manager` kills (smoother and collision-monitor crash tests) are the documented Task 6.2
  failure-injection cleanup (C4): forced terminations, reported separately, never graceful. The other non-SIGINT
  exits in those tests are the deliberately injected kills.
- Two of three suites green is consistent with the C7 rate (19 gz launches per suite); it is not evidence that
  shutdown failures are gone. In the suites C7 occurred in 1 of 57 gz launches (1.8 %), lower than the Stage 3 rates
  (4/103, 5/100) but within their intervals; the rate per launch type is not known.

### Actuator safety during shutdown (pre-registration §2; simulation only)

- The shutdown order is unchanged: Gazebo (the plant, which contains the actuator-side watchdog) is stopped first,
  then the ROS processes. In a graceful stop no command source outlives a running plant: the plant's physics stops
  first.
- During a C7 hang the plant does not finish exiting while the Nav2 stack keeps running for ~10 s until the harness
  SIGINT. The evidence that the plant is no longer stepping is thin: two `/stats` samples per no-watchdog stall
  returned nothing (and a running simulation answered in all 15 Nav2 pre-stop checks), plus stacks showing the
  simulation loop has returned. The watchdog plugin is inside the hung process, so it cannot be relied on during
  that window. Whether DiffDrive could still act is not measured.
- None of this is a real-world safety statement: on a real robot there is no simulator to stop.

## 6. Limitations and open items

- **C7 is upstream and unfixed.** With 19 gz launches per full suite, a suite fails on C7 with probability
  ~1 − 0.98^19 ≈ 32 % at the suite rate (1/57) up to ~1 − 0.955^19 ≈ 58 % at the Stage 3 rate (~4.5 %). Each event costs ~20 s and ends with SIGKILL. Next step: reproduce with a
  debug-symbol gz-sim or `strace -f -e futex` and report upstream with the captures above; or evaluate whether the
  project can avoid the Sensors system's teardown path.
- C3 is not explained; H-KI is only a supported hypothesis. A `launch --debug` capture of a real lingering launch is
  still missing.
- F1 and F3 change classification and timing, not Gazebo; they cannot lower the C7 rate and no improvement in
  reliability is claimed.
- Not every slow stop is C7: `t9d_ab_82` took 3.86 s and exited through the service without any signal (63 threads
  at 3.3 s, teardown not yet begun; no backtrace, no shim). Any kill bound well below the 10 s service wait would
  turn such slow successes into failures, which is one more reason no harness SIGKILL was added.
- Code and test gaps found in review, **not fixed** because any `src/` change would invalidate the frozen-source runs:
  the escalation unit test covers only the `escalating to` form, not `sending signal 'SIGTERM'/'SIGKILL'`;
  `SimSession.escalations` is not filled when the stop ends `still_alive`; `_running` treats any `OSError`
  (including `PermissionError`) as "not running" (pre-existing, and F1 relies on it); the zombie-leader test is
  timing-based (passed in 3/3 suites). Next source change.
- Pre-registration timing: `t9d_m1b_38` started 14 s before Amendment 1 although the amendment text says "runs 1–37"
  (negligible; it belongs to the unchanged baseline series). The diagnostic M2 runs started ~70 s before Amendment 4.
- Sampler resolution 50 ms; all runs on one idle 16-core WSL2 machine; the diagnostic shim was on in the runs with
  backtraces (the A/B and final runs had none).
- `/dev/shm` holds 73 entries, mostly Fast DDS segments, several added per Nav2 run (informational; not cleaned).

## 7. Reproduce

```bash
source /opt/ros/jazzy/setup.bash && source install/setup.bash
python3 results/task9/tools/shutdown_probe.py M1 --n 20 --prefix my_m1 --out /tmp/t9 --domain 201 --shim
python3 results/task9/tools/launch_race.py --n 50 --prefix my_race --out /tmp/t9race
bash results/task9/run_final.sh && bash results/task9/run_suites.sh     # refuse to overwrite their output dirs
python3 results/task9/tools/summarize_stage3.py results/task9/stage3
```

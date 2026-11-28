# Nav2 lifecycle and simulation stability (Task 6.2)

> **Task 9 update** (`docs/SHUTDOWN_TASK9.md`): the gz service-stop hang of §3 (mode 2) is reproduced (4/103, and
> 5/100 without the watchdog plugin), characterised before any signal and classified as upstream gz-sim; it is not
> fixed. The harness's gz exit detection and its `stop_result` reporting were corrected. This file is otherwise the
> unchanged Task 6.2 record.

Simulation infrastructure only. Labels: **evidence** (captured logs, counters, gdb backtraces under `results/task6_2/`)
and **hypothesis** (consistent with the evidence, not proven).

## 1. Failures carried over from Task 6.1

| # | Failure | Before Task 6.2 |
|---|---|---|
| F1 | Nav2 start-up never becomes ready: a lifecycle `change_state` reply is lost | `wd_chain_02`; suite run 3 (Task 6.1) |
| F2 | After a deliberate SIGKILL of a managed node, `lifecycle_manager_navigation` ignores SIGINT and SIGTERM | 12 of 12 Task 6.1 crash runs; in suite run 2 also 11 other Nav2 processes |
| F3 | `gz sim` ignores SIGINT and SIGTERM | Task 5 suites 1–2; Task 6.1 suite run 2; always in the last simulation test of a suite |

## 2. Diagnostics added

- **Hang diagnostics (`sim_process.SimSession.stop`, opt-in via `RAR_HANG_DIAG_DIR`).** For every process still alive
  2.5 s after SIGINT, the hook records `ps`, the per-thread kernel states, and gdb thread backtraces.
  - It runs before `ros2 launch` escalates to SIGTERM.
  - The kernel has `kernel.yama.ptrace_scope = 1`, so gdb can attach only to processes that opt in.
    `results/task6_2/tools/ptrace_any.c` is a diagnostic `LD_PRELOAD` shim that calls
    `prctl(PR_SET_PTRACER, PR_SET_PTRACER_ANY)`. It is used only for diagnostic runs, never in the tests or the
    product, and changes no system setting.
- **`stability_probe.py`:** bounded start/stop loops. For each launch it records:
  - readiness time and every `failed to send response` line;
  - UDP counters (`/proc/net/snmp`), and per-socket drops (`/proc/net/udp`) classified by RTPS well-known port;
  - load average;
  - shutdown result, escalations and leftover processes.
- **`provenance.py`:** each result records Git HEAD, a dirty flag, a SHA-256 fingerprint over every file under `src/`,
  and the SHA-256 of the installed watchdog plugin.

## 3. Root causes

### F1: dropped `change_state` reply at start-up (evidence, with one hypothesis link)

1. **Timing.** In both Task 6.1 failures, the failing node logged
   `failed to send response to /<node>/change_state (timeout): client will not receive response` exactly 148 ms after
   its transition began (`collision_monitor`, `smoother_server`). In the two Task 6.2 reproductions the gap was 112 ms
   (`velocity_smoother`, `s62_start_01`) and 235 ms (`planner_server`, `s62_crashser_03`). Every gap exceeds 100 ms,
   which is consistent with "transition run time + 100 ms"; the end of the transition is not logged, so that sum is not
   checked directly.
2. **rmw behaviour.** The installed `rmw_fastrtps_shared_cpp` 8.4.4 implements a documented "workaround for the race on
   the discovery of services": if the server has not matched the client's **reply reader** yet, it waits up to the
   reply writer's reliability `max_blocking_time`, then drops the reply and returns `RMW_RET_TIMEOUT` (upstream
   `rmw_response.cpp`, Jazzy branch). The Fast DDS default is 100 ms, which with the transition's own run time fits
   the 148 ms.
3. **No recovery in Nav2.** Nav2 1.3.13's lifecycle manager has no service timeout: its parameters are only
   `autostart`, `bond_timeout`, `bond_respawn_max_duration` and `attempt_respawn_reconnection`. One dropped reply
   blocks bring-up forever.
4. **Why discovery is late.** In `results/task6_2/repro/s62_start_*`, 6 of 8 Nav2 start-ups dropped UDP datagrams
   (`RcvbufErrors` 19–260 per launch). Per-socket counters put **every** drop on Fast DDS **metatraffic unicast**
   sockets, which carry discovery. The receive buffers cannot be enlarged without root
   (`net.core.rmem_max = rmem_default = 212992`).
   - A lost SEDP sample is repaired by the next heartbeat/NACK cycle. Fast DDS 2.14 `EDPSimple` uses a 1 s heartbeat
     and a 100 ms NACK response delay. That is ten times the 100 ms reply window.
   - **Hypothesis:** the endpoint that was late in the failures was the manager's reply reader.
   - **Correlation only:** drop counts do not separate failures from successes. The failing `s62_start_01` had 105
     meta drops; successful launches had up to 368. The counters are system-wide, and the time at which the reply reader
     matched was never measured. That loss caused the late matching is therefore a **hypothesis**.
5. **Reproduced:** 2 failures in 14 diagnostic Nav2 launches with the default configuration (`s62_start_01`,
   `s62_crashser_03`), plus 2 of 23 in Task 6.1.

### F2: lifecycle-manager deadlock after a node crash (evidence: gdb backtraces, 5 of 5 reproductions)

`results/task6_2/repro/hang_launch_s62_crash_01.txt`:

1. **Thread 2** is a `nav2_util::NodeThread` running the bond-check timer. It executes
   `checkBondConnections() → reset() → changeStateForAllNodes() → changeStateForNode() →
   LifecycleServiceClient::change_state()`, which waits **without timeout** for the dead node's reply.
2. **Thread 14** is rclcpp's deferred signal handler. On SIGINT it runs `Context::shutdown() →
   LifecycleManager::onRclPreshutdown()`, which destroys the `NodeThread` and therefore **joins Thread 2**.
3. Thread 2 cannot return before the context is shut down, and the shutdown is itself waiting in that join. SIGTERM
   goes through the same handler. Only SIGKILL ends the process.

This is a defect in the installed Nav2. The multi-process hang of Task 6.1 suite run 2 did not reproduce in 6 diagnostic
crash runs. A different shutdown stall, in Fast DDS shared memory, was captured instead (§3.1).

### F3: `gz sim` SIGINT hang (evidence: gdb backtrace, `hang_launch_s62_crashser_02.txt`)

1. **Thread 1**, the simulation thread, was interrupted by SIGINT **inside `malloc`** (`malloc_consolidate`, holding the
   arena lock) during a DART step.
2. gz-common's `onSignal` handler ran gz-sim's stop path **inside the signal handler**: `SensorsPrivate::Stop()` joins
   the sensors render thread.
3. The render thread, tearing down the Ogre scene, blocks in `free()` on the arena lock held by Thread 1.
4. **Thread 61** took the second SIGINT, forwarded by `ros2 launch`, and waits on the handler mutex.

This is an async-signal-safety defect in the installed gz-sim/gz-common, independent of the watchdog plugin (the
earlier occurrences used the no-watchdog model). It is intermittent because it needs SIGINT to land while the main
thread is inside the allocator.

**Second, distinct upstream hang, with the service stop of §4c:** `Server::~Server → SensorsPrivate::Stop() → join()`
waits in normal thread context while 5 system worker threads wait at a `Barrier` (`hang_launch_s62_fix_crash_02.txt`).
It was seen once in 17 service stops. The cause is not determined: there are no debug symbols. Unlike mode 1, this run
used the watchdog model, so plugin involvement is **not excluded**. Task 6.7 saw the same symptom 4 times in 41
`sim_headless` launches, with the plugin active, inert and old (`docs/CMD_WATCHDOG.md` §10).

### 3.1 Fast DDS shared-memory send stall (evidence: 5 gdb captures; trigger not determined)

In five hang captures, at least one Nav2 process was still alive 2.5 s after SIGINT, with a thread blocked in
`pthread_mutex_timedlock` under **Fast DDS `SharedMemTransport::send`**. In all five, the blocked thread is destroying
a ROS entity (publisher, subscription or service) and is publishing the resulting graph update
(`rmw_dds_common::Context::remove_{publisher,subscriber,service}_graph` → `__rmw_publish`) through shared memory. The
lock holder is not visible in any of them.

| Capture | Scenario | Process and destroying call | Outcome |
|---|---|---|---|
| `repro/s62_start_01` | defaults, normal start-up that failed (F1) | `planner_server`: `~Node` → subscription | `planner_server` and the blocked manager escalated to SIGKILL; `stop_wall_s` 10.4 s |
| `repro/s62_fix_crash_04` | fixes a+b+c, smoother SIGKILL; manager already ended by fix c | `planner_server`: publisher, in an executor thread; `bt_navigator`: `~LifecycleNode` → publisher | `planner_server` escalated to SIGKILL; `bt_navigator` exited; 11.0 s |
| `repro/s62_fix2_crash_10` | fixes a+b+c, smoother SIGKILL; manager already ended by fix c | `planner_server`: publisher | exited without escalation; 4.81 s |
| `repro/s62_fix2_crash_12` | fixes a+b+c, smoother SIGKILL; manager already ended by fix c | `bt_navigator`: `~LifecycleNode` → service | exited without escalation; 4.79 s |
| `stage4_focused/s4_start_14` | final binaries, **normal start/stop, no node killed** | `lifecycle_manager`: `Bond::~Bond` → publisher | exited without escalation; 4.83 s |

- **Frequency, as captured:**
  - 1 of 14 default-configuration diagnostic launches;
  - 3 of 17 smoother-crash runs with fixes a+b+c;
  - 1 of 20 normal start/stops on the final binaries.
- **Not tied to the manager deadlock or to node crashes:** `s4_start_14` had neither.
- **Fix c does not prevent it:** in all three fix-c cases the manager had already been ended. In `s62_fix_crash_04`
  the stall still caused an escalation to SIGKILL.
- **Limitations of this evidence:**
  - *Detection bias.* A stall is seen only when a process outlives the 2.5 s capture delay in a run with hang
    diagnostics and the shim. Runs without diagnostics (the suites, Task 6.1) reveal it only if it ends in an
    escalation. Shorter stalls there would go unrecorded.
  - *Observer effect and confound.* All five ran with the diagnostic `LD_PRELOAD` shim, and gdb pauses each process it
    attaches to. `stop_wall_s` includes the 0.57–0.61 s Gazebo service stop and the capture itself, so the stall's
    own duration was not measured. That the three non-escalated runs ended close to `ros2 launch`'s SIGINT timeout is
    an estimate only.
  - *Mechanism.* The lock holder is not identified. Untested hypotheses:
    - a lock left held by a SIGKILLed peer (`s4_start_14` had no SIGKILLed peer);
    - contention during simultaneous shutdown of about 18 processes;
    - an interaction with fix b's 3 s `max_blocking_time` (unverified).
- **Risk:** the smoother-crash suite test requires that no process escalates (`test_watchdog_sim.py`). A stall that
  outlasts `ros2 launch`'s SIGINT timeout fails that test, so this is a likely source of future red suites.

## 4. Fixes (project-local; nothing under `/opt/ros` changed)

| Fix | Change | Rationale |
|---|---|---|
| a (F3) | `SimSession.stop` first calls Gazebo's `/server_control` service with `{stop: true}` (bounded at 10 s, then the old SIGINT path), and records the result | The same teardown then runs in normal thread context, not inside a signal handler. Measured Gazebo exit time: 0.47–0.71 s |
| b (F1) | `config/fastdds_service_reply.xml`: a Fast DDS `<publisher profile_name="service">` profile with `max_blocking_time` 3 s. Both launch files set `FASTRTPS_DEFAULT_PROFILES_FILE` to it unless the user set their own (in which case the profile is silently not applied) | **Intended** to widen the reply writer's 100 ms blocking window of §3 F1. The intent rests on the rmw_fastrtps README for Jazzy (profile named `service`, applied to service-server reply writers), which was not checked against the installed 8.4.4 source. **Not demonstrated:** that the profile is applied to Nav2's reply writers, that the 3 s wait is ever used, and that the late reply-reader match was the cause (§3 F1.4 is a hypothesis). 3 s was chosen to cover two SEDP repair cycles (1 s heartbeat + 100 ms NACK delay). **Not a test-timeout change:** no pre-registered bound uses it |
| c (F2) | `sim_process.end_deadlocked_lifecycle_manager`, **failure-injection shutdown only.** After a deliberate SIGKILL of a managed Nav2 node, if the launch log shows the manager's last transition is `Deactivating <killed node>`, that one process is SIGKILLed **by PID** before SIGINT, and this is recorded in the result (`manager_cleanup`) | It is the diagnosed deadlock, which cannot be resolved project-locally. Ending it first lets every other process shut down normally. Its classification is PID-exact, so `lifecycle_manager_localization` is not excused. Normal shutdowns never use it |
| test | `test_watchdog_sim.py` smoother crash | **Stricter than before:** previously any number of `lifecycle_manager` escalations were tolerated. Now the cleanup must have found the deadlock, and **no** process may escalate or exit unexpectedly |

**Caveats raised in review:**

- **Fix b is a mitigation, not a cure.** It widens a 100 ms window to 3 s. The receive-buffer overflow stays.
  - *Checked* (`results/task6_2/xml_load_check.txt`): the launch sets the variable in node processes
    (`parameter_bridge`, `robot_state_publisher`), and this Fast DDS parses the named file (a malformed copy produces
    `XMLPARSER Error`). Only those two processes were inspected, no Nav2 server.
  - *Not demonstrated (effective application):* that the profile reaches the Nav2 service-reply writers, and whether
    `RMW_FASTRTPS_USE_QOS_FROM_XML` or another rmw setting changes that. The mechanism is therefore a mitigation by
    design, not a measured effect. Both launch files skip it silently if `FASTRTPS_DEFAULT_PROFILES_FILE` is already set.
  - *Not measured:* a negative control (e.g. a 1 ms profile, which should bring the failures back if the mechanism and
    the profile are right); the match-delay distribution; and the cost. A server's executor can block up to 3 s per
    reply while a reply reader is unmatched, for example when the client has already left.
  - *Not recorded:* result JSONs do not record the profile path or whether it was skipped. Runs with the fix are
    identified by the source fingerprint and by time.
  - *Comparison confounders* (§5.2): the before and after groups were run sequentially, not interleaved, with
    different mixes of modes, domain IDs and diagnostic-shim use.
  - *Follow-ups (open):* read the rmw_fastrtps 8.4.4 source; run an interleaved A/B (profile versus no profile, with
    the shim in both arms) of at least 40 launches per arm; record the effective profile in every result file.
- **Fix a is harness-only.** A user who presses Ctrl-C on `ros2 launch` still takes the signal path (F3 mode 1). No test
  asserts that `gz_stop.exited` is true: a silent fallback to SIGINT would be accepted. In the suites the fallback was
  never needed (all smoother-crash runs: exited via the service).
- **Fix c couples the crash test to the upstream bug** (it requires `deadlock` to be true). It does not test the
  manager's own shutdown, and any real node crash, for example under a future supervisor, still deadlocks the manager.
- **Shim confound:** the 20-run focused series ran with the diagnostic `LD_PRELOAD` shim. The three suites ran without
  it.

**Negative result:** setting `FASTDDS_BUILTIN_TRANSPORTS=SHM` did not move discovery off UDP. Traffic stayed about
35k datagrams per launch and receive-buffer drops continued (`s62_shm_start_*`). The setting was not adopted.

## 5. Results

All bounded and sequential, one launch at a time, on an idle 16-core WSL2 machine.

### 5.1 Diagnostic series (`results/task6_2/repro/`)

| Series | Configuration | Runs | Ready | Reply drops | Shutdown |
|---|---|---|---|---|---|
| `s62_crash_01`, `s62_crashser_01..05` | defaults, smoother SIGKILL | 6 | 5 | 1 (`crashser_03`) | manager deadlock 6/6; gz SIGINT hang 1 (`crashser_02`) |
| `s62_start_01..08` | defaults, normal | 8 | 7 | 1 (`start_01`) | clean 7; `start_01` manager + `planner_server` hang |
| `s62_shm_start_01..08` | `FASTDDS_BUILTIN_TRANSPORTS=SHM` (negative result, not adopted) | 8 | 8 | 0 | clean 8 |
| `s62_fix_crash_01..05` | fixes a+b+c, smoother SIGKILL | 5 | 5 | 0 | clean 3; gz service-stop hang 1 (`fix_crash_02`); `planner_server` SHM stall 1 (`fix_crash_04`) |
| `s62_fix2_crash_01..12` | fixes a+b+c, smoother SIGKILL | 12 | 12 | 0 | **no escalation, no unexpected exit, no leftover: 12** (stored `shutdown.ok` is `false` in all 12; see note below). SHM stall captured in 2 of them (`fix2_crash_10`, `_12`), which exited without escalation |

**Note on `"ok": false` in the 12 `s62_fix2_crash` files (historical files not edited).** `stability_probe` takes
`shutdown.ok` from `classify_launch_log`, where `ok` means "no unexpected exit and no escalation". It is computed before
the probe removes the deliberately ended lifecycle manager from `unexpected_exits` (`stability_probe.py`, after
`manager_cleanup`), and it is not recomputed afterwards. In these runs the manager is SIGKILLed on purpose, so the stored
`ok` is `false` by construction and carries no information; `watchdog_experiment.py` does recompute it. The claim is
therefore based on the fields, and the 12 stored files agree on each of them:

| Field (all 12 runs) | Value |
|---|---|
| `ready_s` / `change_state_drops` | ready in every run / 0 dropped replies |
| `shutdown.hang_lines` / `escalations` | empty: `ros2 launch` never escalated beyond SIGINT |
| `shutdown.unexpected_exits` | empty after removing the manager (recorded in `manager_cleanup.deadlock: true`) |
| exits other than by SIGINT | exactly two per run, both expected: the killed `velocity_smoother` and the manager ended by fix c (both -9) |
| `stop_result` / `gz_stop.exited` | `sigint` / true (Gazebo stopped via the service in 0.57–0.71 s) |
| `leftovers` / `stray_worlds` | empty / empty |

"Clean" is not used for these runs. This establishes that, for these 12 runs, the harness's shutdown completed without
`ros2 launch` escalation. It does not show that the manager exits by itself (it never gets the chance, §4 fix c), and
two runs sat close to the launch timeout because of the SHM stall (§3.1). Reading "clean 12" from the stored `ok` field
is wrong, in both directions.

### 5.2 Final binaries (Stage 4; source fingerprint in `results/task6_2/stage4_source_identity.json`)

- **Normal Nav2 start/stop** (`stage4_focused/s4_start_01..20`, diagnostic shim on):
  - Readiness: **20/20 ready** in 7.8–9.0 s, **0 dropped replies**. Discovery datagrams were still dropped in 18 of 20
    launches (1–378, nearly all on metatraffic sockets), so the start-up survived the same loss conditions.
  - Gazebo: exited via `/server_control` in 19 of 20, in 0.49–0.71 s.
  - Shutdown: **18 of 20 without escalation, unexpected exit or leftover** (stored `ok` true; one of the 18,
    `s4_start_14`, had an SHM send stall captured and exited in 4.83 s, §3.1). The two others:
    - `s4_start_18`: the gz service stop did not finish; Gazebo then also ignored SIGINT and SIGTERM (second gz mode,
      §3).
    - `s4_start_01`: every child process "finished cleanly", but **`ros2 launch` itself did not exit** until the harness
      sent SIGTERM after its 40 s bound. The hook does not capture the launch process, so the cause is unknown.
      **Hypothesis:** a launch shutdown race triggered because Gazebo exited just before SIGINT, i.e. a possible side
      effect of fix a. Seen in 1 of 37 runs with fix a, and 0 of 22 without.
- **Start-up readiness overall:**
  - Before the fix: 4 failures in 37 Nav2 launches (2 in Task 6.1 measured runs plus the suite run, 2 in this task's
    diagnostics).
  - With fix b: **0 in 46** (37 probe launches, 3 Stage 4 experiment launches, 6 in the suites). One-sided Fisher exact
    over the 37 probe launches: p ≈ 0.06. The 8 SHM-variable launches belong to neither group. That is suggestive,
    not causal evidence:
    - **Not interleaved.** The "before" and "after" runs were sequential, in different sessions, with different mode mixes,
      domain IDs and times of day.
    - **Shim confound.** Of the 37 "before" launches, 23 ran in Task 6.1 without the shim and 14 (the diagnostic series) with it.
      All 37 "after" probe launches ran with it. Restricted to shim-on launches the comparison is 2 of 14 versus 0 of 37
      (Fisher one-sided p ≈ 0.07, recomputed from the result files).
    - **Effect not isolated.** Fix b was always applied together with fixes a and c, the profile's effective application
      is not demonstrated (§4), and no negative control was run.
    - The 0 of 46 has an upper 95 % bound of about 6.5 %, which overlaps the earlier rate (4 of 37 ≈ 11 %).
- **Watchdog core** (`stage4_core/s4_wd_{plant,smoother,chain}`) and **one Nav2 goal** (`s4_goal`):
  - Every Task 6.1 check passed (P, Q, R, O and N, with N1–N3 for the goal).
  - The goal SUCCEEDED, and every gated Task 6 check passed. The original S4, S7 and G4 still fail as informational
    checks, as before. Largest forwarded-command gap: 0.081 s.
  - All four shut down cleanly. In smoother and chain, the deadlocked manager was ended by fix c and nothing else
    escalated.
- **Three consecutive full suites**, with no source change or retry in between, run without the diagnostic shim:

  | Run | Time | `colcon test-result` |
  |---|---|---|
  | 1 | 11:23:43–11:31:08 | **107 tests, 0 errors, 0 failures** (exit 0) |
  | 2 | 11:31:09–11:38:35 | **107 tests, 0 errors, 0 failures** (exit 0) |
  | 3 | 11:38:35–11:46:00 | **107 tests, 0 errors, 0 failures** (exit 0) |

  107 = the 103 Task 6.1 tests plus 4 helper tests. No leftover processes after any run (`suite{1,2,3}_leftovers.txt`).
  Each suite's per-test results and launch logs were copied to `results/task6_2/suite_pytest_dirs/` after Stage 4.
  - In all three suites the smoother-crash test recorded the Stage 4 fingerprint, the manager deadlock detected and
    ended, Gazebo exited via the service in 0.59–0.66 s, and a clean shutdown. No log in them contains a dropped reply.
  - The source fingerprint recomputed after Stage 4 (`post_stage4_source_identity.json`) equals the one recorded before
    it (`6362b540…`), and the plugin SHA-256 is unchanged.

## 6. Remaining limitations and risks

- (Added in Task 8 review.) `repro/s62_start_06` also contains an unlisted `waypoint_follower` exit with SIGSEGV (−11)
  at shutdown (`launch_s62_start_06.log:537`, `unexpected_exits` in its JSON), although §5.1 counts that series as
  clean. Task 8 saw the same kind of exit in `opennav_docking` (`results/task8/comparison/t8c_S_start2_02`; the kernel
  log shows a write fault in libc, `results/task8/dmesg_segfault_t8c_S_start2_02.txt`). There is no backtrace. One
  hypothesis is a bond teardown race made likelier by the double SIGINT (process-group SIGINT plus launch's
  forwarded SIGINT).

- **Rare shutdown failures that the suite does not cover.** In the 20-run focused series, 2 launches did not shut down
  cleanly: the second gz hang mode, and the lingering `ros2 launch` process. At about 5 % each per launch, and with
  about 15 launches per suite, a future suite can still fail. Three green suites do not show these are gone.
- **gz-sim Sensors teardown hang** (`join` on a thread ID that no longer exists): this is upstream, its cause is not
  determined (no debug symbols), and there is no project-local fix.
- **Nav2 lifecycle-manager deadlock after a node crash:** upstream and still present. Fix c only makes the
  failure-injection shutdown explicit and recorded; it does not repair Nav2.
- **Fast DDS SHM send stall:** captured five times, in three different Nav2 processes (`planner_server`, `bt_navigator`, `lifecycle_manager`), including one normal start/stop
  with no node killed (§3.1). It is not tied to the manager deadlock and fix c does not prevent it. Its trigger is not
  determined, it caused one escalation to SIGKILL after fix c (`s62_fix_crash_04`), and it can fail the suite's strict
  no-escalation assertion.
- **Fix b narrows the race window but cannot remove it.** If discovery repair takes longer than 3 s, for example under
  heavy load, a reply can still be dropped and Nav2 still waits forever. Only an idle machine was tested.
- **Shim limit:** the diagnostic shim is needed for backtraces because of `ptrace_scope = 1`. Without it, hangs record
  only `ps` output and thread states.
- **Unchanged open items:**
  - from Week 1: the failed 50 ms LiDAR criterion, the post-hoc IMU stamp tolerance, zero odometry covariance;
  - from Task 6: the exploratory amendments (S4, S7, G4 still fail in their original form);
  - from Task 6.1: the watchdog limitations.

## 7. Reproduce

```bash
source /opt/ros/jazzy/setup.bash && colcon build --symlink-install && source install/setup.bash
bash results/task6_2/run_stage4.sh             # focused series, watchdog core + goal, three full suites (~32 min)
# diagnostics with backtraces (shim only for diagnosis; same path as run_stage4.sh, which builds it if missing):
gcc -shared -fPIC -O2 -o results/task6_2/tools/ptrace_any.so results/task6_2/tools/ptrace_any.c
RAR_HANG_DIAG_DIR=/tmp/diag LD_PRELOAD=$PWD/results/task6_2/tools/ptrace_any.so \
  python3 -m rar_sim_bringup.stability_probe nav2 --n 5 --crash velocity_smoother --run-prefix my_crash --out /tmp/diag
```

The shim is applied only by the inline `LD_PRELOAD=` prefix of that one command; never `export` it. If the library is
missing, the dynamic loader only prints a warning and the run continues without the shim (no backtraces), and
`stability_probe` records the requested `ld_preload` value, not whether the library loaded. The ignore rule in
`.gitignore` keeps the compiled `results/task6_2/tools/ptrace_any.so` out of Git; only `ptrace_any.c` is tracked.
`run_stage4.sh` gained its build line after the Stage 4 run (that run used the already built library), and nothing
else in it changed.

## 8. Review pass (read-only)

No blockers. Main points, each addressed above or listed as a limitation:

1. F1's mechanism is plausible; the role of packet loss is correlational (relabelled).
2. Fix b's effect is not directly verified, and there is no negative control (partly checked; the rest stated).
3. Fix a is not shown to lower the overall gz hang rate (about 1/14 before, 2/40 after), adds the lingering-launch
   event, and is harness-only (stated).
4. Suite evidence was not preserved and the fingerprint was recorded only once (fixed: directories copied, fingerprint
   re-verified).
5. Docs were incomplete at review time (completed).
6. Fix c is narrow and justified, the F2 backtrace counts as evidence, and the test now depends on the upstream bug
   (stated).

The reviewer's verdicts:

- Root causes: F2 identified; F3 mode 1 identified (n = 1 backtrace); F3 mode 2 undetermined; F1 partly a hypothesis.
- Three green suites: tested as stated, but weak evidence of stability on their own.
- Residual instability: not yet characterised at review time; §5–6 now document it.

`results/task6_2/tools/ptrace_any.so` is a local build artifact of `ptrace_any.c`. It is excluded by a narrowly scoped
`.gitignore` rule (Task 6.4); only the `.c` source is committed.

## 9. Tracked follow-ups (open, not solved)

Added at Task 6.4 from the Task 6.3b specialist audits (Nav2/lifecycle, safety and
verification review passes). None of these has been fixed or re-measured here; this task changed documentation, the ignore
rule and one build line in `run_stage4.sh` only.

- **Intermittent shutdown failures remain:** the second `gz sim` hang mode (service stop), the lingering `ros2 launch`
  (§5.2), the SHM send stall (§3.1) and the SIGINT-in-`malloc` hang (§3 F3, reachable by a user's Ctrl-C because fix a
  is harness-only). Three green suites do not show they are gone.
- **Upstream Nav2 lifecycle-manager deadlock after a node crash** is unresolved. Fix c only ends the manager by PID
  without proving the deadlock, and `test_watchdog_sim.py` requires `deadlock` to be true. Proposed: send SIGINT to the
  manager alone first and require it to still be alive, so that the test detects the bug instead of assuming it.
  `nav2_experiment.py` crash mode has no manager cleanup.
- **Fast DDS profile:** verify with the rmw source or a negative control, then an interleaved A/B (§4, fix b).
- **Watchdog configuration: addressed in Task 6.7 (`docs/CMD_WATCHDOG.md` §10).**
  - What was wrong: `timeout` had no upper bound, and the parse flag was ignored. The pre-fix runs show `1e9` and
    `0.25s` were both accepted.
  - What is in place now: 0.01–0.5 s bounds, strict parsing, required and unknown or repeated elements checked, and
    canonical topic distinctness. These are unit-tested.
  - Simulation: 18 fail-closed runs passed every safety check, with a positive and a negative control. One of them
    (`c67_fc_malformed_timeout_03`) failed its shutdown verdict on the gz service-stop hang.
  - Still open: the 0.5 s maximum is a policy bound whose stop-time cross-check is a model prediction. The `Configure`
    exception paths have never been exercised.
- **Watchdog bypass and self-failure assumptions:** another gz publisher on `/cmd_vel_guarded`, or a model without the
  watchdog (`robot_sdf:=`), bypasses it, and only `watchdog_experiment` checks. That DiffDrive reads only
  `/cmd_vel_guarded` is inferred. It rests on the SDF, on O2 in every default-model run, and since Task 6.7 on 18
  fail-closed runs (`docs/CMD_WATCHDOG.md` §10). Gazebo's DiffDrive source was not inspected.
  A plugin crash or hang, a stale-but-live publisher, SIGSTOP of a source, a world reset and NaN input in a running
  simulation are untested (§3 failure model in `docs/CMD_WATCHDOG.md`). Since Task 6.7, fail-closed (six variants),
  the positive and negative controls and the collision-monitor kill are automated tests (`test_watchdog_sim.py`), and
  every Task 6.7 result records the plugin hash. The 31 Task 6.1 `wd_*.json` files still record none.
- **All stopping evidence is simulated**, from a deterministic physics engine at RTF about 1 on an idle machine. Ground
  truth comes from the simulator and does not exist on a real robot. Nothing here is a real-world safety guarantee.
- **Earlier acceptance criteria that failed or were set post hoc stay open:** the failed 50 ms LiDAR stamp-lag
  criterion, the post-hoc IMU stamp tolerance, zero odometry covariance, and the original forms of S4, S7 and G4.
- **Record-keeping:** record the effective Fast DDS profile, the plugin hash and whether the shim loaded in every
  result file; the Week 1 baseline experiments have not been re-run on the watchdog model.

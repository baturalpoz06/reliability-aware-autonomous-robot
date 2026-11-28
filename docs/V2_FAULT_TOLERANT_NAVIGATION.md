# V2 Fault-Tolerant Navigation (Task 13)

Status: **implemented, unit/ROS-only tested, live-validated (12 runs) and benchmarked (48 runs)**. Sections 1–5 were
written before implementation (Phase A); sections 6–9 record what was built and measured. V1 (`nav2_enforced.launch.py` with default parameters) stays unchanged as the benchmark reference.
**V2 is opt-in.** Simulation only; nothing here is a real-world safety claim.

## 1. Why V1 loses missions (evidence: Task 12D campaign `rosout`)

| Fault | First Nav2 error | Time after onset | Mechanism |
|---|---|---|---|
| R1/R4 LiDAR drop | `controller_server`: "Exception in transformPose: Lookup would require extrapolation into the future … Unable to transform goal pose into costmap frame" | about 1.1–1.2 s | AMCL publishes `map→odom` only when it processes a scan, future-dated by `transform_tolerance` 1.0 s. About 1 s after the last scan, the transform is stale and goal transformation fails |
| R2 odometry + TF drop | `controller_server`: "Failed to transform end pose to global frame" | about 1.4 s | `odom→base_footprint` disappears |
| R3 1 s LiDAR gaps | same as R1, at the end of a gap (+1.13 s) | 3/23 runs | the same race, only when a gap lasts just long enough |

In every case `follow_path` aborts. The upstream Jazzy tree runs recoveries only when `WouldAControllerRecoveryHelp`
accepts the error code (unknown, patience exceeded, failed to make progress, no valid control). A TF failure is not
one of them, so `NavigateRecovery` fails at once and `navigate_to_pose` is ABORTED about 30 ms later. Its
`number_of_retries=6` is never used.

The aborts occur identically in B and V1. V1 only stopped the robot sooner.

## 2. What existing Nav2 mechanisms can do, and what they cannot

**Already handled by Nav2:**
- `/odom` message loss with TF intact (R5): the goal stays active while the limiter holds the robot, and the
  progress checker's 10 s allowance covers the stop.
- Collision Monitor stops on invalid sources.
- BT recoveries for controller patience and progress errors.

**Evaluated and not chosen: a V2 behaviour tree that also recovers from TF errors** (`Wait` until the transform
returns). Reasons:
1. It changes Nav2 configuration, so the arms would no longer share identical Nav2 behaviour.
2. The tree cannot see the supervisor or limiter, so it cannot tell a safety interruption from an unrelated failure.
3. It cannot express a permanent-fault rule or a global mission deadline other than the 90 s wall `Timeout`.
4. A tree that keeps retrying on TF errors also retries on genuine localisation failures.

**Chosen: a separate mission layer that owns the mission, not the Nav2 action.** Nav2 parameters and the BT stay
byte-identical in every arm. The mission layer sits beside Nav2 and only sends and cancels `navigate_to_pose` goals.

## 3. Architecture

```
mission request ──► rar_mission_manager ──(NavigateToPose goals: send / cancel only)──► bt_navigator
                     ▲   ▲   ▲   ▲
   supervisor decision│   │   │   └── navigate_to_pose/_action/status (all goals, duplicate check)
   limiter status ────┘   │   └────── TF map→base_footprint, map→odom stamp (AMCL alive)
                 /clock ──┘
command chain (unchanged): smoother → limiter → Collision Monitor → bridge → watchdog → DiffDrive
```

**The mission manager publishes no velocity command and never subscribes to the command chain.** It cannot bypass
the supervisor, limiter, Collision Monitor or watchdog. The graph gate verifies this.

- **Pure logic:** `rar_sim_bringup/mission_manager.py` (no ROS).
- **ROS adapter:** `rar_sim_bringup/mission_manager_node.py` (`rar_mission_manager`).
- **Interfaces:**
  - in: `/rar_mission/goal` (`geometry_msgs/PoseStamped`), `/rar_mission/cancel` (`std_msgs/Empty`),
    `/rar_mission/estop` (`std_msgs/Bool`);
  - out: `/rar_mission/status` (`diagnostic_msgs/DiagnosticArray`, 10 Hz and on every transition).

### 3.1 State machine

| State | Meaning | Leaves to |
|---|---|---|
| `IDLE` | no mission | `SUBMITTING` on a mission request |
| `SUBMITTING` | goal sent, acceptance pending (bounded by `accept_timeout_s`) | `ACTIVE` when accepted; `WAITING` when rejected or timed out (counts as an attempt) |
| `ACTIVE` | a Nav2 goal of this mission is accepted and not terminal | `SUCCEEDED` when Nav2 succeeds; `WAITING` on a safety-related abort (fault-aware) or any abort (generic); `FAILED` on an unrelated abort (fault-aware) |
| `WAITING` | no active goal; the target is kept | `SUBMITTING` when the policy's readiness rule holds; `FAILED` on retry-budget exhaustion, permanent fault or deadline |
| `CANCELING` | operator cancel or e-stop: cancel sent | `CANCELED` / `ESTOPPED` when the goal is terminal or the bound expires |
| terminal | `SUCCEEDED`, `FAILED(reason)`, `CANCELED`, `ESTOPPED` | never resubmits |

Deadline, e-stop and cancel are checked first in every state. An **aborted Nav2 goal is never treated as active**:
every attempt has its own goal ID and terminal status, and the mission target is held separately from the goal
handle.

### 3.2 Policies

| Policy | Arm | After an abort | Readiness to resubmit |
|---|---|---|---|
| `fault_aware` | V2 | resubmit only if the abort was **safety-related**; otherwise `FAILED(NAV_ABORT_UNRELATED)` | supervisor NORMAL, fresh and continuously so for `ready_settle_s`; limiter fresh and not revoked; TF `map→base_footprint` fresh **and** the `map→odom` stamp advanced since the interruption began (AMCL resumed); no active goal on the server; cooldown elapsed; budget and deadline left |
| `generic` | retry control | resubmit after **any** abort | only cooldown, no active goal on the server, budget and deadline (no fault awareness) |

**Safety-related abort:** at the abort, the supervisor decision is not NORMAL, or it left NORMAL within
`attribution_window_s` before the abort, or the decision stream is stale.

**Permanent fault (fault-aware):** the interruption lasts longer than `max_interruption_s` without readiness. The
result is `FAILED(PERMANENT_FAULT)` and no further goal is sent. The supervisor and limiter keep the robot stopped,
as in V1.

### 3.3 Safety invariants

| ID | Invariant |
|---|---|
| I1 | The mission manager publishes no command-chain topic; graph gate `mission_manager_no_cmd`. |
| I2 | At most one goal of the mission is non-terminal; no submission while the action status shows any active goal. |
| I3 | Submissions are at least `min_resubmit_interval_s` apart; at most `max_attempts` goals per mission. |
| I4 | No submission after a terminal state, after the deadline, or after cancel or e-stop. |
| I5 | Fault-aware resubmission requires positive, fresh evidence (I2, plus fresh NORMAL, fresh limiter and fresh TF with advanced AMCL stamp); missing or malformed telemetry counts as not ready. |
| I6 | Stale or queued decisions (decision `decision_wall_s` older than `max_decision_age_s` on the shared monotonic clock) are not evidence. |
| I7 | A backward simulation-clock jump fails the mission (cancel, `FAILED(CLOCK_DISCONTINUITY)`); a forward jump resets the readiness settle timer. |

## 4. Adaptive recovery (supervisor, opt-in `recovery_policy: adaptive`)

**V1 rule** (unchanged default `fixed`): leave `RECOVERY_PENDING` after `recovery_s` = 2.0 s wall of clean critical
evidence, at least 20 new reports and at least 1.0 s of sim time. NORMAL additionally needs `recovery_s` of fully
clean evaluations. V1 data:
- clearance → NORMAL took 2.27–2.61 s;
- about 2.0 s of that is the fixed hold;
- motion resumed after about 3.0–3.3 s.

**Adaptive rule.** The hold `H` replaces `recovery_s` in both conditions above:

    H = clamp(H_min + α · D, H_min, H_max),   H_min = 1.0 s, α = 0.2, H_max = recovery_s = 2.0 s

`D` is the wall duration of the STOP episode, from STOP entry until critical evidence became clean.

The fixed `H = recovery_s` applies unless **all** of the following hold:
1. the episode involved only LiDAR or odometry sensor states. A clock discontinuity, monitor restart, stale or
   missing diagnostics, or a clock not RUNNING keep the conservative rule;
2. the previous STOP episode ended more than `recurrence_window_s` = 30 s before this one began (isolated, not
   recurring);
3. positive evidence of restored update frequency: since recovery began, each critical sensor's valid-message
   counter advanced by at least `max(K_s, ρ · f_s · Δsim)`, where:
   - `K` = 5 for LiDAR and 28 for odometry (1 s at the nominal 5 Hz and 27.8 Hz);
   - ρ = 0.8;
   - `Δsim` = sim time since recovery began;
4. the 20-report and 1.0 s-sim requirements still hold, and NORMAL still requires full cleanliness (yaw-rate
   consistency CONSISTENT, IMU HEALTHY) for `H`.

**Bounds:**
- `1.0 s ≤ H ≤ 2.0 s`. The adaptive hold is never longer than V1 and never shorter than 1.0 s.
- 1.0 s equals the 20-report requirement at the 20 Hz monitor rate and 5 LiDAR periods.

**What stays unchanged:** escalation is still immediate. Recurring faults fall back to 2.0 s, and every critical
check is kept. α is an engineering choice, not fitted to data. A 3 s outage gives H ≈ 1.56 s, about 0.4–0.5 s
shorter than V1. The benchmark measures the effect with a fixed-recovery ablation.

**Dynamic reliability scoring is not added.** No existing evidence shows that a continuous score would change a
recovery decision beyond rules 1–3.

## 5. Benchmark tooling corrections for future experiments (Phase D)

1. Pre-`/clock` receptions: `masking()` ignores `None` stamps (they precede any window).
2. A missing analysis is classified `incomplete` (reason `analysis_error`). The graph gate is read from
   `result.json`.
3. Scorer option `cm_window_aware`: a Collision Monitor halt starting inside a stop window is `intended_stop`.
4. `analyze(..., detection_onset='confirmed')`: latency is measured from the relay's confirmed edge.
5. The conflict guard recognises `rar_benchmark` / `rar_sim_bringup.benchmark_harness` processes.

Defaults keep the historical behaviour. The V1 campaign's analysis therefore stays reproducible with the same
functions, and new campaigns opt in to the corrected rules.

## 6. Implementation (Task 13)

| File | Change |
|---|---|
| `rar_sim_bringup/mission_manager.py` | New: pure engine (state machine §3.1, policies §3.2, invariants §3.3). |
| `rar_sim_bringup/mission_manager_node.py` | New: ROS adapter, entry point `rar_mission_manager`. Single-threaded executor, 10 Hz steady-clock step. Event log (`event_log_path`) flushed and fsynced per transition, so the record survives a blocked shutdown. |
| `rar_sim_bringup/safety_supervisor.py` | Opt-in `recovery_policy='adaptive'` (§4). The default `fixed` path is the V1 rule; all 53 V1 supervisor tests pass unchanged. The start-up episode (before the first NORMAL) never counts as a recurring fault. STOP episodes ending in DEGRADED do count. |
| `rar_sim_bringup/safety_supervisor_node.py` | Declares the adaptive parameters. Publishes `recovery_policy`, `recovery_hold_s` and `recovery_basis` only when the policy is not `fixed`. |
| `launch/nav2_enforced.launch.py` | Opt-in arguments `supervisor_recovery_policy`, `start_mission_manager`, `mission_policy`, `mission_event_log`. Nothing is passed at the defaults. |
| `launch/nav2_benchmark.launch.py` | Arms `v2`, `v2fixed`, `retry` on the enforced stack. |
| `benchmark_core.py`, `benchmark_scoring.py`, `benchmark_campaign.py`, `benchmark_harness.py` | Tooling fixes (§5); arm codes V/F/G; mission-arm graph checks; harness mission flow (target sent to the manager, mission status and goal lifecycle recorded, operator cancel through `/rar_mission/cancel`); `analysis_rules='v2'` for new runs; `--plan-file` for preregistered plans. |

Parameters (defaults): `max_attempts` 4, `min_resubmit_interval_s` 3.0, `deadline_sim_s` 110 (wall backstop 220),
`accept_timeout_s` 5, `cancel_timeout_s` 5, `max_decision_age_s` 0.5, `max_limiter_age_s` 0.5, `ready_settle_s` 0.5,
`attribution_window_s` 3.0, `max_interruption_s` 10, `tf_max_age_s` 0.5, `clock_jump_s` 1.0.
Adaptive: `recovery_min_s` 1.0, `recovery_alpha` 0.2, `recurrence_window_s` 30, `adaptive_rate_fraction` 0.8,
`lidar_min_valid` 5, `odom_min_valid` 28.

Defects found and fixed before any Gazebo run (by tests):
1. **Recurrence and the start-up episode.** The supervisor's start-up STOP episode counted as a previous fault, so
   every real fault within 30 s of start-up would have used the conservative hold.
2. **First-mission deadlock.** The manager treated a never-received action status as unknown and blocked. The
   status topic is transient-local and is published only on goal changes, so the first mission could never start.
3. **Lost cancels.** Operator cancels and e-stop were not queued to the adapter, and deadline cancels could be
   duplicated.
4. **Single-attempt policy.** Policy `none` could resubmit after a rejection.
5. **Conflict guard false matches.** The guard also matched `vim`/`grep` command lines that merely mention an
   executable name (pre-existing in the matching rule; tightened).

## 7. Test coverage (non-simulation)

| Suite | Tests | Covers |
|---|---|---|
| `test_mission_manager.py` | 36 | normal success; temporary LiDAR loss; odom+TF loss and TF restoration; failure to restore TF; AMCL not resumed; permanent fault; repeated and intermittent faults with budget exhaustion; unrelated abort; attribution window; generic policy and its budget; single-attempt policy; deadline (active and waiting); operator cancel during recovery and while active; cancel timeout; e-stop priority; supervisor loss; unobservable supervisor; limiter failure and contradiction; duplicate-goal prevention; status topic not yet published; restart-loop interval; no early resubmission during RECOVERY_PENDING; stale queued decisions; malformed and future-stamped telemetry; backward and forward clock jumps; acceptance timeout with late goal cancelled; terminal attempts never revived; external cancel; config validation |
| `test_mission_manager_node.py` | 7 | real node in-process with a fake `navigate_to_pose` server, supervisor, limiter and TF (private ROS domain): normal mission; safety abort with resubmission only after NORMAL **and** AMCL resumed; unrelated abort; permanent fault; operator cancel through the action server; supervisor loss; generic budget; at most one concurrent goal; event-log persistence |
| `test_adaptive_recovery.py` | 19 | the fixed policy equals V1; start-up episode; hold formula for 1/3/6 s faults; odometry; bounds 1.0–2.0 s; recurrence and window expiry; low message rate and missing counters fall back to 2.0 s; inconsistency; clock-discontinuity and stale-diagnostics episodes use the fixed hold; relapse during recovery; escalation unchanged; IMU degrade unchanged; STOP→DEGRADED counts for recurrence; config validation |
| `test_task13_tooling.py` | 28 | the five tooling fixes; the sealed R3_M1_P_r02 now analyzes; V1-rule analysis reproduces a sealed analysis exactly; V1 plan sha unchanged; arm codes; mission-arm graph checks; launch arm table |

Full non-simulation suite (`RAR_SKIP_SIM=1 colcon test`) on the frozen benchmark source `2987dd5d…`: **601 tests, 0 errors,
0 failures, 27 skipped.** An earlier run (before the last two changes) gave 600 tests with 1 failure: The
failure was `test_fault_relay` (`_NODE_NAME_UNKNOWN_` DDS discovery race). That module is unchanged since the V1
freeze, and it passed 17/17 in each of three isolated reruns. It is a known flaky test, not a regression.

## 8. Reproduction

```bash
source /opt/ros/jazzy/setup.bash && colcon build --symlink-install && source install/setup.bash
# V2 on the shipped enforced launch (live topics, opt-in):
ros2 launch rar_sim_bringup nav2_enforced.launch.py start_mission_manager:=true supervisor_recovery_policy:=adaptive
ros2 topic pub --once /rar_mission/goal geometry_msgs/PoseStamped "{header: {frame_id: map}, pose: {position: {x: 0.55, y: 0.55}, orientation: {w: 1.0}}}"
# Benchmark arms (fault injection): one run, or the frozen plan
ros2 run rar_sim_bringup rar_benchmark run --scenario R1 --mission M1 --arm v2 --rep 0 --out-root <new dir> --domain-id 150
ros2 run rar_sim_bringup rar_benchmark_campaign start --campaign-dir <new dir> --plan-file results/task13/benchmark/benchmark_plan.json
# Analysis (no ROS):
python3 results/task13/analysis/extract_v2.py <campaign dir> runs.jsonl
python3 results/task13/analysis/stats_v2.py runs.jsonl <out> --historical results/task12e/runs.jsonl
```

Note: the Task 12E reproduction scripts (`results/task12e/analysis/`) check that the working tree equals the V1
freeze `64daa024…`. After Task 13 that check reports the changed files. The V1 numbers stay reproducible because
the analysis defaults (`rules='v1'`, `cm_window_aware=False`) keep the historical behaviour; tests confirm this on a
sealed run. Exact identity needs the frozen source.

## 9. Live validation and comparative benchmark (summary)

**Live validation:** 12/12 valid (`results/task13/validation/VALIDATION.md`); no safety defect.

**Benchmark:** 48/48 valid (`results/task13/benchmark/RESULTS.md`). Arms: standard Nav2 (B), V1 (P), V2 (V), the
generic retry control (G) and V2 with the fixed hold (F).

| Question | Result (simulation; n = 2–4 per cell) |
|---|---|
| Mission continuity, R1 + R2 | V 8/8 [63, 100 %] vs historical V1 0/14 and standard Nav2 0/14 (Fisher 3·10⁻⁶, historical). The generic retry control also succeeded 8/8: fault awareness is **not** shown to add successes for 3 s faults |
| Fault awareness, V vs G | goals per mission R1/R2 3 → 2, R4 4 → 1; goals sent while not NORMAL 22 → 0; R4 diagnosed `PERMANENT_FAULT` (V) vs `RETRY_BUDGET_EXHAUSTED` (G) |
| Safety non-regression | exposure, stopping and detection at V1 level; 0 unsafe events, 0 contacts, 0 false stops (V2 arms: 17.8 healthy min, upper 0.21 /min) |
| Adaptive vs fixed hold | clearance → NORMAL −0.45 s [−0.47, −0.42] (R5), −0.84 s [−0.87, −0.82] (R3 first window); clearance → motion −0.40 s (R5), −1.12 s (R3); recurring windows unchanged. Completion effect inconclusive |
| Cost | R0 CPU +1.05 cores vs V1 (mostly the Python node's sim-time `/clock` processing, measured ROS-only), RSS +99 MiB; RTF unchanged. The evidence wait delays the final goal by about 1.1 s compared with blind retrying |

**Abort reported as a defect by the benchmark: corrected in Task 14.** An R3 abort (fixed hold) fell outside the 3 s
attribution window and was classified as unrelated, so the mission failed. The Task 14 investigation showed it was a
`compute_path_to_pose` acknowledgement timeout, not a progress-checker abort
(`results/task13/benchmark/ERRATUM_TASK14.md`). §10 describes the causal attribution added in Task 14.

**Limitations:**
- Simulation only; one world, one robot, two missions; small n.
- No obstacle in the path during faults: harm avoidance is untested.
- The manager thresholds and the adaptive α are engineering choices.
- The guest wall clock is uncalibrated.
- In this stack, the generic retry control's goals during faults were harmless only because the V1 limiter held the
  robot.

## 10. Task 14 hardening (final source `26b09326…`)

### 10.1 Causal abort attribution (`attribution='causal'`, default; `'window'` = Task 13 rule)

For an aborted goal `g` at wall time `t_a`, with Nav2 result code `c` and the supervisor decision stream `S`:

1. `S` is stale at `t_a`:
   - **unrelated** if `c` is known and not in TF ∪ PROGRESS and `g` had no safety interruption;
   - **safety** otherwise.
2. `S(t_a) ≠ NORMAL`, or the last non-NORMAL decision was at or after `t_a − 3 s`: **safety** (immediate).
3. `c ∈ PROGRESS = {104, 105, 107}` and the last non-NORMAL decision **observed while `g` was open** was at or after
   `t_a − (T_progress + T_recovery)`: **safety** (delayed).
   - `T_progress` = 10 s is Nav2's `movement_time_allowance`.
   - `T_recovery` = 10 s is the behaviour `time_allowance` of Spin and BackUp.
4. Otherwise: **unrelated**. A fault-aware mission fails with `NAV_ABORT_UNRELATED`.

TF = {102, 202}. Planner codes (2xx except 202), other controller codes, and safety holds of earlier goals never
qualify under rule 3. A safety classification only permits resubmission. Every readiness condition (§3.2) is still
required, and budget, deadline, cancel and e-stop rules apply unchanged.

Each attempt records `error_code`, `error_msg`, `abort_reason` and `safety_interruptions`
(status `attempt_log`, `mission_events.jsonl`). If the result reply is lost, the terminal status on the action-status
topic is used after 2 s, with an unknown code.

### 10.2 Sampled simulation time (`clock_mode='sampled'`, default; `'subscription'` = Task 13)

Simulation time is taken from the supervisor decisions' `monitor_stamp_s`, only from decisions accepted as fresh. The
node runs with `use_sim_time:=false`, so rclpy no longer processes every `/clock` message in Python.
- Backward and forward jump detection apply to these samples.
- The sim deadline uses `sim_last + (wall − wall_last)`. This is conservative when samples stop (supervisor loss) at
  RTF ≤ 1. The wall backstop is unchanged.
- Offline (identical load, n = 3), the manager node used 0.357 cores in subscription mode against 0.070 sampled at
  333 Hz `/clock`, and 0.444 against 0.067 at 1 kHz.
- Live (R0, n = 2 per arm, descriptive), the launch tree used V 4.79, Task 13 manager 5.71 and V1 4.85 cores.

### 10.3 Validation

- **Tests:** 69 engine tests and 10 ROS-only node tests.
- **Full non-simulation suite:** 639 tests, 0 failures.
- **Targeted live validation:** 20/20 valid, 0 unsafe events (`results/task14/RESULTS.md`).
- **Recorded Nav2 codes:** every recorded abort carried `TF_ERROR` (102) under the immediate rule.
- **Delayed rule:** progress failures occurred but Nav2 recovered them, so the delayed rule was not exercised live.

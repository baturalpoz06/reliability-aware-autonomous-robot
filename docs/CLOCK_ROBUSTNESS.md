# Clock-stall robustness of the sensor diagnostics (Task 10C)

Simulation only. The monitors stay **passive diagnostics**: they publish `diagnostic_msgs/DiagnosticArray` and nothing
else, command nothing, and give no actuator safety guarantee. Evidence: `results/task10c/` (pre-registration with hash
log, session `t10c_p01`, analysis, offline replay, final-source test logs).

## 1. Summary

| Item | Before (Task 10A/10B) | After (Task 10C) |
|---|---|---|
| Stall bound (wall time without a change of the simulation clock) | 2.0 s, one evaluation | **0.5 s**, at least 2 consecutive evaluations without change |
| Detection latency (Gazebo, from the last clock change seen by the recorder) | 1.902 s (`t10b_i01`, anchor late) | **0.521 s** (`t10c_p01`; 0.504 s from the first frozen diagnostics array) |
| HEALTHY / CONSISTENT on frozen evidence before detection | about 1.9 s | design bound about 0.55 s plus timer and delivery jitter; observed 0.47 s after the last clock change (`t10c_p01`, n = 1) |
| Clock status | `clock_stalled` key on each sensor | also a `<prefix>: sim_clock` status: RUNNING (OK) / STALLED (ERROR) / NO_CLOCK (STALE) |
| Yaw-rate consistency during a stall | UNAVAILABLE via inputs (`INPUT_IMU_UNKNOWN`) | UNAVAILABLE with reason `CLOCK_STALLED`, evidence discarded |
| Recovery after a stall | immediately HEALTHY on the pre-freeze samples (age looked small again) | only after k = 2 messages **newer than the stall** (`AWAITING_FRESH_DATA_AFTER_CLOCK_STALL` until then) |

## 2. Root cause of the old 1.9 s delay (Phase 1)

- Evaluation and publication already ran on an rclpy timer created with `ClockType.STEADY_TIME` (0.05 s), so they never
  stopped during a pause. A ROS-time timer would stop with `/clock`; it was not used.
- All freshness logic (arrival ages, stamp checks, consistency residual age) uses the node's ROS clock, which is
  simulation time under `use_sim_time`: frozen time freezes every age, so nothing turned STALE.
- Liveness was already judged on `time.monotonic()`: STALLED once the ROS clock had not changed between evaluations for
  more than `clock_stall_wall_s` = **2.0 s** of wall time. The 1.9 s observed in Task 10B is that configured threshold
  (measured from the last evaluation that saw progress, and the `t10b_i01` anchor came after the freeze).
- Found while inspecting: after a resume the pre-freeze sample looked fresh again (arrival age = a few ms of new
  simulation time), so sensors returned to HEALTHY without any new message.

## 3. Design

**Time sources.** Simulation time (ROS clock) for everything about sensor data; a monotonic wall clock
(`time.monotonic`, the same steady source as the evaluation timer) only for clock liveness. Diagnostic header stamps stay
simulation time (frozen while paused).

**Liveness rule** (`MonitorSet.evaluate(now, wall_now)`, `sensor_health.py`): an evaluation counts as progress if the
clock value *changed* since the previous evaluation (a backward jump is a live clock too and is handled as a
discontinuity). STALLED when `wall_now − wall of last progress > clock_stall_wall_s` **and** at least
`clock_stall_min_evals` consecutive evaluations saw no change. The second condition rejects one late evaluation after
a stall of the monitor process itself: rclpy runs the overdue timer before the queued `/clock` message, so that one
evaluation sees the old value; the next one sees the new value. Only changes count, not the rate: a real-time factor of
0.02 is not a stall as long as the clock changes within 0.5 s.

**Parameters** (node, defaults): `clock_stall_wall_s` 0.5, `clock_stall_min_evals` 2, `publish_period_s` 0.05. Basis for
0.5 s (`results/task10c/tools/clock_gaps.py` → `analysis/clock_gaps.json`; the Task 10B.1 recorder kept every fifth
`/clock` message, GUI and capture load, real-time factor 0.7–0.8): wall-time gaps between clock changes had p50 0.016 s,
p99 0.046–0.052 s, p99.9 0.11–0.12 s outside the two known recorder blocks. During the monitoring phase (from the start
of the sensor monitors) the largest such gap was 0.26 s. **During Nav2 and GUI start-up, before any monitor ran, gaps of
0.42, 0.56 s (r01) and 1.11, 0.59, 0.67 s (r02) occurred**; each lies inside an equally long gap in the recorder's
receipt of all topics (IMU too), so each is a recorder stall or a real simulator stall, which this data cannot separate.
The bound was chosen with the monitoring-phase figure; it was not validated against start-up load. `/clock` advances in
0.003 s simulation steps (`t10c_p01`), so a running clock changes within 0.5 s of wall time down to a real-time factor of
about 0.006.

**States and reason codes**

| Status | During a stall | After the clock runs again |
|---|---|---|
| `sim_clock` | STALLED, level ERROR, `CLOCK_STALLED`; keys `wall_since_progress_s`, `stall_bound_s`, `no_advance_evals`, `stall_count` | RUNNING (OK) at the first evaluation that sees a change |
| each sensor | would-be-HEALTHY → UNKNOWN `CLOCK_STALLED` (checked before the k-count); STALE and INVALID kept | UNKNOWN `AWAITING_FRESH_DATA_AFTER_CLOCK_STALL` until k = 2 new messages; STALE `TIMEOUT` if none arrive within `stale_after_s` |
| `yaw_rate_consistency` | UNAVAILABLE `CLOCK_STALLED` (+ input reasons), all evidence discarded every evaluation | UNAVAILABLE until inputs are HEALTHY and `persist_off_s` (0.5 s simulation time) of new residuals are within tolerance |
| before the first clock message | `sim_clock` NO_CLOCK (STALE); sensors UNKNOWN `NO_CLOCK`; not counted as a stall episode | |

**Fresh-data gate.** When a stall starts, each sensor records (frozen clock value, newest valid stamp) and resets its
consecutive-valid count. Afterwards a message counts only if it arrives after the frozen clock value **and** carries a
newer stamp; others (queued, repeated or re-sent old messages) are counted in `ignored_after_stall` and change nothing.
Only counted messages are fed to the consistency check. The gate opens after k counted valid messages. Two gaps
in the gate (review): a pre-freeze message that is *delivered* only after the resume (newer stamp, later arrival) counts
as fresh; and a sensor whose stamps do not advance stays AWAITING_FRESH after a stall and then turns STALE (`TIMEOUT`),
although messages still arrive, because ignored messages do not refresh the arrival age.

**Clock jumps, startup, restarts.** Unchanged Task 10A handling (backward jump clears all evidence; forward jump > 5 s
requires new data); both also work during or at the end of a stall. A monitor started while the simulation is paused
is RUNNING until the bound has passed (its first evaluation counts as progress), so messages queued at the frozen
value can look HEALTHY for that ≤ 0.5 s window, as after any freeze; then STALLED, and never HEALTHY again until new
messages arrive (review M3; the unit test asserts exactly this).

**Semantics changed on purpose (and only these):** the stall bound and confirmation; CLOCK_STALLED now takes precedence
over INSUFFICIENT_CONSECUTIVE_VALID (both UNKNOWN); recovery after a stall needs new messages; the `sim_clock` status;
the explicit consistency reason. Two Task 10A unit tests that encoded the old behaviour were updated (immediate HEALTHY
after resume; a stall from one late evaluation). Everything else in Tasks 10A/10B is unchanged.

## 4. Verification

**Unit tests** (`test_clock_liveness.py`, 19 tests, separately controlled fake simulation and wall clocks; plus the updated
Task 10A/10B suites): normal advancement; real-time factors 0.7, 0.2, 0.02; bursty clock within the bound; a clock
changing less often than the bound (reported STALLED, documented limit); freeze with the **pre-defined latency bound
(T, T + P] = (0.5, 0.55] s from the last evaluation that saw a change, measured 0.55 s**; statuses produced every period
while frozen; one late evaluation after a monitor stall (no STALLED); a pause shorter than the bound (not reported);
repeated old messages during the freeze (ignored); recovery only on new messages (not frozen, not re-sent old stamps);
no messages during or after the freeze (STALE after the clock runs); backward jump while stalled; forward jump on resume;
startup without clock (NO_CLOCK, no stall episode); monitor restarted while paused; parameter validation; consistency
UNAVAILABLE while stalled and CONSISTENT again only after ≥ 0.5 s of new residuals. Final source: 82 sensor tests
pass; unit-only suite (`RAR_SKIP_SIM=1`) 275 tests, 0 failures, 27 skipped (all simulation tests). Node level
(`test_sensor_health_node.py`, rclpy, test-driven `/clock`): `sim_clock` STALLED with level ERROR 0.45–1.0 s after the freeze, ≥ 20
diagnostics arrays received during the freeze with one frozen header stamp, sensors CLOCK_STALLED with
`ignored_after_stall` > 0, consistency `CLOCK_STALLED`, recovery and `stall_count` 1 after the resume.

**Gazebo session `t10c_p01`** (pre-registered, run once; `sim_headless`, robot at rest, world paused 4 s with
`gz service /world/default/control`, requests sent from separate processes so the recorder kept spinning):

| Expectation | Result |
|---|---|
| E1 STALLED (ERROR) 0.45–0.80 s after A1 (last clock change seen by the recorder) | **Met:** 0.521 s after A1, 0.504 s after A2 (first array with the frozen stamp 15.300 s) |
| E2 no HEALTHY / CONSISTENT from detection to resume; all CLOCK_STALLED within 0.1 s | **Met:** 70 records, all sensors and consistency CLOCK_STALLED in the same array as the first STALLED |
| E3 ≥ 60 arrays during the pause, one frozen stamp | **Met:** 72 arrays in 3.6 s, all stamped 15.300 |
| E4 RUNNING ≤ 0.3 s after the first clock change; first HEALTHY after ≥ 2 new valid messages; CONSISTENT ≤ 2.0 s wall and ≥ 0.5 s simulation time after resume | **Met:** RUNNING 0.020 s after; LiDAR HEALTHY 0.368 s after (+2 valid, AWAITING_FRESH before), odometry 0.119 s (+3), IMU 0.020 s (+3, same array); CONSISTENT 0.619 s wall / 0.618 s simulation time after |
| E5 no STALLED outside [A1, resume request + 0.3 s]; no SUSPECT | **Not met as worded:** 2 STALLED records at 0.31 and 0.36 s after the resume *request*. The world only resumed when the request returned: the first clock change came 0.395 s after the request, and both records precede it, so they are correct STALLED reports; the window was anchored on the request, not on the clock. 0 SUSPECT |

Also observed: Gazebo kept publishing `/clock` while paused (2287 messages, all 15.300 s); the pause took effect when
the `gz service` call returned (0.40 s after it was sent). **Defect found in this session and fixed afterwards:** the
NO_CLOCK start-up period was counted as a stall episode (`stall_count` 2 at the end instead of 1). The review then found
that the same period also returned `stalled = true`, so during the first seconds of the session (before the first
`/clock`) the sensors carried `clock_stalled=true` and consistency the reason `CLOCK_STALLED` while `sim_clock` correctly
said NO_CLOCK. Both are fixed: only a clock that has run can stall (unit-tested; **not re-run in Gazebo**). The session
ran with fingerprint `1472e385f058`; the final source is recorded in `results/task10c/final_source/`; it differs from the
session source only by these two fixes, their test assertions, a stronger restart test and three line wraps
(earlier records kept in `final_source/pre_lint/` and `final_source/pre_review/`). Shutdown clean (Gazebo stopped through `/server_control` in 0.67 s, no
escalation, no leftover).

**Offline replay B** (pre-registered; the `/clock` receipt series of Task 10B.1 runs through `MonitorSet`): **not met as
pre-registered.** Besides the two known recorder blocks, `t10b1_r02` shows two more STALLED episodes of 0.60 s (wall
11314.0) and 0.15 s (wall 11329.7) duration, during Nav2 and GUI start-up before any monitor ran; the underlying
no-change gaps were 1.11 s and 0.67 s (a STALLED episode starts only after the 0.5 s bound). The 0.59 s and 0.56 s gaps
produced no episode: the replayed series is subsampled and evaluated on a 0.05 s grid, so its effective bound is about
0.55–0.6 s. Each gap lies inside a gap of the recorder's receipt of *all* topics (IMU too), so it is either a recorder
stall or a real simulator stall; a replay of the recorder's receipt times cannot tell. `t10b1_r01` shows none outside its
recorder block. A monitor process that is itself starved would not report these (the second evaluation sees the clock),
so the replay over-counts if they were recorder stalls. The replay reuses the data that motivated the bound, so it is
not an independent validation; the false-STALLED rate under load is unknown.

## 5. Remaining risks and limitations

- **Up to about 0.5–0.55 s of HEALTHY / CONSISTENT on frozen evidence** after a freeze (measured ≤ 0.47 s here); pauses
  shorter than the bound are never reported.
- **False STALLED is possible** if the simulation clock really does not change for more than 0.5 s of wall time while
  the simulation is meant to run (extreme load, a real-time factor below about 0.006, or bursty `/clock` delivery more
  than 0.5 s apart). That is a true "no time progress" condition, but a supervisor must not read it as a sensor fault.
  Under the GUI and capture load of Task 10B.1 the largest gap during the monitoring phase was 0.26 s, but start-up gaps
  of 0.56–1.11 s occurred (§3); whether a monitor would have reported them, and whether they were real, is unknown.
- "Slow simulation is not a stall" is **tested with fake clocks** (real-time factors 0.7, 0.2, 0.02); in Gazebo only the
  replay of one load condition supports it, with the start-up anomalies above.
- The (0.5, 0.55] s latency bound assumes an exactly periodic evaluation; real timer jitter and delivery add to it
  (Gazebo: 0.521 s, n = 1).
- A world reset to exactly 0.0 s is ignored by the clock handling (`now <= 0` means "no clock"; pre-existing Task 10A
  behaviour).
- A monitor-process stall longer than the bound followed by **two** evaluations before `/clock` is processed would also
  report STALLED; rclpy's executor order makes this unlikely, but it is not excluded.
- One Gazebo session at rest, headless, on one machine; not tested: pause during motion, repeated pauses, real `/clock`
  loss (bridge crash), GUI load during a pause, real robots.
- Liveness says only that time progresses. It says nothing about sensor accuracy; HEALTHY still means "recent and
  structurally valid".
- The Task 10B.1 per-sensor UNKNOWN/STALE flicker under load and the Task 10B 0.09 rad/s excursion remain open.

## 6. Implications for a future reliability-aware supervisor (not implemented)

- Treat `sim_clock` STALLED or NO_CLOCK as "time basis invalid": no sensor or consistency status is trustworthy then,
  whatever it says; UNKNOWN and UNAVAILABLE mean "not known good", never OK.
- Account for the 0.5 s detection window: decisions that must not rest on frozen data need their own margin.
- The diagnostics header stamp is simulation time and freezes with the clock, so a supervisor cannot tell a dead or
  starved monitor from a paused simulation by the stamp; it needs its own wall-clock check that diagnostics keep
  arriving. `RUNNING` also does not cover pauses shorter than 0.5 s.
- Act only through the existing safety architecture (single `/cmd_vel` owner, Collision Monitor, actuator watchdog).
  In simulation a frozen clock also freezes the robot; the actuator watchdog uses simulation time as well, so this work
  does not add a real-world guarantee.

# Reliability-aware velocity enforcement, opt-in (Task 11B)

Simulation only, **opt-in**: the default launches (`sim_headless`, `nav2_headless`) and their command routing are
unchanged; enforcement exists only in `launch/nav2_enforced.launch.py`. Nothing here is a physical safety guarantee.
Evidence: `results/task11b/` (pre-registration with hash log, two Gazebo sessions, analyses, baseline, final source).

## 1. Baseline (Phase 1)

- Default chain (recorded live in earlier tasks and again here): `controller_server`, `behavior_server`, `docking_server`
  (remapped) → `/cmd_vel_nav` → `velocity_smoother` → `/cmd_vel_smoothed` → `collision_monitor` → `/cmd_vel` →
  `ros_gz_bridge` → `CmdVelWatchdog` (gz system plugin, 0.25 s simulation time) → `/cmd_vel_guarded` → DiffDrive. All ROS
  stages carry `geometry_msgs/msg/Twist` (no `enable_stamped_cmd_vel` in the parameters; confirmed live).
- Installed Collision Monitor (nav2_collision_monitor 1.3.13): no timer; `process()` runs only from the input callback,
  so **no input → no output**. `stop_pub_timeout` (2.0 s) only ends the repetition of zero after a stop. Its parameters
  here: one `FootprintApproach` polygon (APPROACH, 1.2 s), source `scan`.
- Task 11A supervisor: source unchanged since its final record (`f8bebe4855cd`, all hashes match); the recorded-diagnostics
  replay re-run here meets R1–R5 with identical numbers (`results/task11b/baseline/`), 47 supervisor tests pass. The current
  supervisor was also exercised in Gazebo by both sessions below (the Task 11A demonstration predated its review changes).

## 2. Architecture

```
velocity_smoother -> /cmd_vel_smoothed -> rar_velocity_limiter -> /cmd_vel_limited -> collision_monitor -> /cmd_vel
  -> ros_gz_bridge -> CmdVelWatchdog (gz) -> /cmd_vel_guarded -> DiffDrive
rar_sensor_health -> /diagnostics -> rar_safety_supervisor (Task 11A) -> /rar_supervisor/diagnostics -> limiter
```

- `velocity_limiter.py` (core, pure Python) and `velocity_limiter_node.py` (`rar_velocity_limiter`).
- `nav2_enforced.launch.py`: includes the unchanged `nav2_headless.launch.py` with **one** node-targeted remap,
  `collision_monitor:cmd_vel_smoothed → cmd_vel_limited`; no parameter file is changed. With
  `start_reliability_nodes:=true` (default) it also starts the monitor, the supervisor and the limiter.
- Live graph in both sessions: `/cmd_vel_smoothed` subscribed only by the limiter (not by the Collision Monitor);
  `/cmd_vel_limited`: 1 publisher (limiter), subscriber `collision_monitor`; `/cmd_vel`: 1 publisher (`collision_monitor`),
  subscriber `ros_gz_bridge`; all `Twist`. The limiter refuses to publish on `cmd_vel`, `cmd_vel_nav`, `cmd_vel_smoothed`,
  `cmd_vel_guarded`; it publishes only `/cmd_vel_limited` and `/rar_limiter/diagnostics`.

**Decision → command mapping** (core): output = input × one factor f ∈ [0, 1] with f = min(1, v_max/|v|, ω_max/|ω|)
(norms of the linear and angular vectors), so curvature and signs are kept and no component can grow; zero-valued
components impose no bound (rotation in place is bounded by ω only; reverse motion by |v|).

| Decision (latest trusted) | Envelope (min of the supervisor's and this table) |
|---|---|
| NORMAL | 0.15 m/s, 0.5 rad/s (= the velocity smoother's limits) |
| DEGRADED | 0.075 m/s, 0.25 rad/s |
| RECOVERY_PENDING | at most DEGRADED; zero when `stop_required` (after a STOP episode) |
| STOP_REQUIRED | zero |
| no decision, decision older than 0.25 s (by receipt time **and** by the supervisor's own monotonic decision time), malformed decision, decision time in the future, non-finite command | zero |

Duplicate or out-of-order decisions (same or older than the newest decision time ever accepted) are ignored and do not
refresh the age; a malformed message discards the current decision but not that ordering memory (review M2: otherwise a
late NORMAL could override a newer STOP). **The decision topic must have exactly one publisher** (checked on every
command and timer tick); none or several give zero (`DECISION_PUBLISHERS_NOT_ONE`; review M2: a second supervisor, e.g.
from `supervisor_shadow.launch.py`, would otherwise interleave). The protected-topic check uses the **resolved** output
name, so a remap onto `/cmd_vel` is refused too. Event-driven: one output per input command; the steady 0.05 s timer only publishes
status and **one** zero when the envelope drops to zero while the last output was non-zero. It never re-sends an old
command. Provenance: by status name and content only; nothing authenticates the publisher (same host assumed for the
decision-time check).

## 3. Verification without Gazebo

`test_velocity_limiter.py` (31 tests after the review): pass-through in NORMAL, common-factor scaling (curvature kept), rotation in
place, reverse and negative rotation, a randomized negative control (8000 commands: no component grows, no sign changes,
envelope respected), inflated envelopes cannot raise limits, RECOVERY_PENDING never gets the NORMAL envelope, zero for
STOP / recovery-after-STOP / no decision / stale (boundary 0.25 s) / old decision delivered now / duplicate / out-of-order
/ six malformed message forms / decision time in the future / non-finite input, a NORMAL → DEGRADED → STOP → RECOVERY →
NORMAL sequence; after the review also: ordering memory across a malformed message, publisher count 0/1/2/5, infinite
timeout rejected. `test_velocity_limiter_node.py` (9, incl. a remap onto `cmd_vel` refused): with a fake supervisor and smoother, the node follows NORMAL,
DEGRADED, STOP, malformed and back; when the supervisor disappears its output is zero 0.2–0.8 s later; when commands and
decisions both stop it sends exactly one zero; protected output topics are refused (5 forms); it publishes only its two
topics; the launch file contains exactly one remap and no parameter-file change (a text check only: **the shipped launch with
`start_reliability_nodes:=true` was never run**, see §6). The final limiter tests were run three times in a row
(`final_source/limiter_tests_3x.txt`). The node test's 0.6 s STOP step checks the end state only; the "within one
command" figure comes from Gazebo (A3).

## 4. Gazebo sessions (pre-registered, each run once)

**Session A `t11b_a01`** (decisions from a supervisor on the faulted stream; robot from (−2.0, −0.5, 0)):

| Check | Result |
|---|---|
| A1 NORMAL | **met**: GT 0.100 m/s (command 0.10), GT yaw rate 0.500 rad/s |
| A2 DEGRADED | **not met as worded.** GT yaw rate 0.250 rad/s under DEGRADED (command 0.5), limiter |ω| ≤ 0.25 throughout DEGRADED and RECOVERY_PENDING, but the registered window "until 0.5 s *after* the NORMAL decision" includes the allowed re-acceleration: 0.50 rad/s was reached 0.4 s after NORMAL. Before NORMAL the maximum was 0.25 rad/s (first > 0.28 at 0.169 s after NORMAL; post-hoc check). No early restoration was observed. |
| A3 STOP (odometry INVALID while driving 0.10 m/s) | **met**: limiter zero 0.041 s (wall) after the decision arrived, actuator zero 0.012 s (sim) later, at rest 0.34 s (sim) after the decision, **additional stopping distance 0.011 m** |
| A3 STOP (LiDAR STALE while turning 0.5 rad/s) | **met**: limiter zero 0.038 s, actuator zero 0.042 s, at rest 0.50 s, **additional rotation 0.104 rad** |
| A4 RECOVERY after STOP | **met**: 0 non-zero actuator commands and GT at rest from the fault end to NORMAL (commands kept arriving); motion resumed within 1 s after NORMAL in the LiDAR event (in the odometry event the command had ended before NORMAL, so resumption was not tested) |
| A5 graph | **met** (see §2) |
| A7 false alarms | the unconnected live-stream supervisor stayed NORMAL (0 other decisions in 972 records) |

Latency chain (A6): odometry fault → monitor INVALID 0.052 s (sim) → supervisor decision 0.011 s (wall) → limiter zero
0.041 s → actuator 0.012 s → rest 0.34 s. LiDAR drop → monitor STALE 0.364 s (its 0.5 s stale bound minus the last scan
age) → decision 0.015 s → limiter 0.038 s → actuator 0.042 s → rest 0.50 s. IMU bias → consistency SUSPECT 0.539 s (the
0.5 s persistence) → DEGRADED 0.012 s (the A6 script looked for an IMU state change, which a bias does not cause;
these two numbers and the A2 figures before/after NORMAL are post hoc: `analysis/t11b_a01_posthoc.json`).

**Session B `t11b_b01`** (decisions from a supervisor on the live monitor; robot from (−1.75, 0, 0), turning 0.5 rad/s):

| Check | Result |
|---|---|
| B1 supervisor SIGKILL | **met**: limiter zero 0.259 s (wall) after the kill (0.25 s decision timeout), actuator 0.036 s later, at rest 0.46 s after that; no non-zero actuator command until the restarted supervisor was NORMAL (it first published 1.4 s after its restart, `AWAITING_DIAGNOSTICS`, then 2 s recovery); motion resumed after NORMAL |
| B2 limiter SIGKILL | **met** (after an analysis correction, below): no `/cmd_vel_limited` and no `/cmd_vel` message after the kill (the Collision Monitor fell silent), the watchdog applied zero (`timeout`) 0.258 s (sim) after the last `/cmd_vel`, at rest 0.44 s later; the last non-zero actuator command was the in-flight one 0.006 s after the last `/cmd_vel` |
| B3 monitor SIGKILL | **met as worded, but the motion part is vacuous**: supervisor STOP (`DIAGNOSTICS_STALE`) 0.524 s after the kill, limiter zero; however the robot was already at rest, because the limiter restarted 3 s earlier had not received any decision yet (it stayed `NO_DECISION` → zero for about 2.5 s until DDS discovery completed). So B3 shows the decision path, not a stop from motion. |
| B4 clock stop (3.4 s pause) | **met**: STOP 0.56 s after the last clock change (`CLOCK_STALLED`), NORMAL 2.56 s after the clock moved again, 0 non-zero actuator commands before NORMAL |
| B5 Collision Monitor after the limiter | **met**: driving 0.10 m/s at the pillar with the limiter forwarding 0.10 (NORMAL), the Collision Monitor (action APPROACH, code 3) reduced the actuator command and stopped the robot (final actuator command 0); minimum footprint–pillar clearance 0.241 m. (The "61 zero actuator records" count in the analysis also matches records before the motion started; the evidence is the action type, the final stop and the clearance. No control run without the Collision Monitor.) |

All decision transitions in session B are explained by the scripted events; no unexpected STOP or DEGRADED.

**Disclosed corrections and anomalies.** The first B analysis (`analysis/t11b_b01_analysis_v1.json`) marked B2 failed
because its stale-command search was not bounded at the limiter restart and counted the motion afterwards; the bounded
version is in `t11b_b01_analysis.json` (an implementation error of the registered check, corrected after seeing the
data). The B3 vacuity was found when inspecting the data. The harness reused one log-file name per restarted process, so
the logs of the killed supervisor, limiter and monitor were overwritten by their restarts (the recorded topics are
complete). Lint-only edits to the limiter node and a test docstring followed the sessions (no as-run copy was kept, so
"lint-only" cannot be shown by a diff), and after the review the M2 fixes below. The sessions ran with fingerprint
`30e0da9803ad`; the final source `7ea5d67ba223` (`final_source/`, after the review fixes; pre-review records in
`final_source/pre_review/`) passes 169 focused tests (40 limiter, 47 supervisor, 82 sensor) and the unit-only suite:
362 tests, 0 failures, 27 skipped (simulation tests); flake8 clean on the new files.
Shutdown: both sessions clean (Gazebo stopped through `/server_control`, no escalation, no leftover); the killed process
groups were still listed as alive (zombie leaders not reaped by the harness) until the harness exited; no process remained.

## 5. Failure handling (the ten required cases)

| Case | Covered by | Behaviour |
|---|---|---|
| 1 supervisor dies | B1, node test | zero after 0.25 s |
| 2 limiter dies | B2 | Collision Monitor silent, watchdog zero after 0.25 s (sim) |
| 3 diagnostics publisher stops | B3 (decision path), Task 11A | supervisor STOP after 0.5 s → zero |
| 4 STOP_REQUIRED | A3, unit and node tests | zero within one command or 0.05 s |
| 5 DEGRADED | A2, unit and node tests | common-factor scaling |
| 6 stale / duplicate decision | unit tests (+ B1) | ignored, zero after 0.25 s |
| 7 clock stops | B4 | STOP after ~0.5 s; the robot is frozen with the simulation anyway |
| 8 recovery with incomplete evidence | A4, B1, B4 | zero (after STOP) or DEGRADED envelope until NORMAL |
| 9 Collision Monitor stronger | B5 | Collision Monitor after the limiter wins |
| 10 watchdog without fresh command | B2 | zero after 0.25 s (sim) |

## 6. Limits and conditions

- **Abrupt changes**: the limiter's zero bypasses the smoother's deceleration limit (0.011 m / 0.10 rad overshoot here at
  0.10 m/s / 0.5 rad/s), and on recovery the smoother's already-high command is released as a step (0.25 → 0.5 rad/s within
  0.4 s). A ramp in the limiter would be needed before higher speeds or real hardware.
- **Restart latency**: a restarted limiter or supervisor needs about 1.5–2.5 s of DDS discovery before it acts; it stays
  zero meanwhile (fail-closed, but unavailable).
- **The watchdog is inside Gazebo** and uses simulation time: a frozen or crashed simulator is not covered by an
  independent mechanism; on a robot this needs a hardware path.
- **Nuisance zeros**: the limiter log of session A shows STOP/RECOVERY changes and one `DECISION_STALE` during start-up
  (before T0): with a 0.25 s decision timeout, a Python supervisor stalled under load can zero the command briefly.
- **No authentication and no exclusivity enforcement elsewhere**: nothing prevents another node from publishing on
  `/cmd_vel_limited` or `/cmd_vel` (the existing test harnesses that publish `/cmd_vel` directly bypass the limiter by
  design).
- The supervisor's own status keeps `mode=SHADOW` / `enforcement=disabled`: that describes the supervisor (it never
  commands); enforcement is reported by the limiter's status (`enforcement=active`).
- **False stops**: inherited from Tasks 10C/11A (clock-stall bound 0.5 s, diagnostics timeout 0.5 s, unknown false-alarm
  rate under load); here the live-stream supervisor had 0 false decisions in one session (A: 972 decisions, the whole run took about
  75 s of wall time including start-up; headless).
- **Realtime clock steps (Task 11B.1, b05 false stop; root cause established by exclusion and timing, not directly
  observed; corrected and tested without Gazebo; not yet revalidated live)**:
  DDS reception stamps are `CLOCK_REALTIME` (Fast DDS 2.14 `system_clock`). On this WSL2 host `systemd-timesyncd` steps
  that clock by about +2.9 s every 32 s. The limiter converted stamps to monotonic time with the offset at callback time, so
  a step while a valid NORMAL decision was in flight dated it 3 s early: `DECISION_TIME_IN_FUTURE`, reported as
  `DECISION_MALFORMED`, ~50 ms of zero output (2 samples, 0.5 rad/s demand) during clean driving. The same mechanism can
  make a fresh command look `COMMAND_STALE`, and a backward step could hide real backlog. `velocity_limiter.ReceptionClock`
  keeps the realtime-monotonic offset history (sampled on every callback and 20 Hz tick) and returns the oldest reception
  time consistent with it; without a step it equals the previous conversion (except that a stamp in the future is now
  stale), an inconsistent reception time is treated as stale (`RECEPTION_TIME_UNKNOWN`); a missing stamp still counts as
  received now, as before. Timeouts, the future-time check, envelopes and the ramp are unchanged. The limiter
  status now names the revocation problem (`revoke_problem`) and counts steps (`realtime_steps`,
  `last_realtime_step_s`). Task 11B.2: the supervisor's diagnostics freshness now uses the same `ReceptionClock`
  (before, a backward step during a supervisor stall could make queued stale reports look fresh and allow a fresh
  NORMAL decision; reproduced deterministically on the old node and prevented on the new one; a report with an
  inconsistent reception time is not accepted, `reception_unknown`). Delay before DDS reception is still not covered. Wall-clock
  RTF figures and wall-time thresholds are measured in this guest clock, which ran about 9 % slow
  against NTP (+2.93 s per 32.25 s), so wall-time limits are correspondingly more lenient in true time.
- Decision provenance is by name; the decision-time check assumes one host.
- Two sessions, one run each, conservative speeds, in-place rotation and short straight segments; no full navigation
  goal ran with enforcement; no GUI load.
- **Enforcement must stay disabled (default)** until: a Gazebo run of the shipped launch path
  (`start_reliability_nodes:=true`, never exercised; both sessions started the nodes themselves), a ramped limiter, a
  navigation series with enforcement and a pre-registered false-stop rate, a repeat of B3 with the robot moving, a kill
  test during a Nav2 goal, and a re-run of the Gazebo checks on the post-review limiter (the review fixes were tested
  without Gazebo only).

## 7. Recommendation

Keep the opt-in route: in these two sessions every fail-closed property held (including process loss), no competing
`/cmd_vel` publisher exists, and the Collision Monitor and watchdog stay in the chain. It is **not yet ready to be the
default** or for fault-aware navigation benchmarks without the items in §6; the next step is a small pre-registered
navigation series with enforcement on, measuring false stops and goal success against enforcement off.

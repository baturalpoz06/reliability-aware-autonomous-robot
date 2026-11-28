# Reliability-aware safety supervisor, shadow mode (Task 11A)

Simulation only. **SHADOW MODE: the supervisor decides and reports; it commands nothing.** Its speed envelope and
`stop_required` flag are diagnostic outputs. Nothing in Task 11A touches the command chain, Nav2, the Collision Monitor,
the actuator watchdog or the robot model. Evidence: `results/task11a/`.

## 1. Interface found (Phase 1)

| Item | Actual |
|---|---|
| Monitor output | `diagnostic_msgs/DiagnosticArray` on `/diagnostics` (faulted demo monitor: `/rar_fault/diagnostics`), reliable, depth 10, every 0.05 s on a steady timer (it keeps publishing while simulation time is paused) |
| Status names | `<prefix>: sim_clock`, `<prefix>: lidar`, `<prefix>: imu`, `<prefix>: odom`, `<prefix>: yaw_rate_consistency`; prefix `sensor_health` (node default), `sensor_health_live` / `sensor_health_faulted` (demo launch) |
| Sensor keys | `state` (UNKNOWN / HEALTHY / STALE / INVALID), `reasons`, `topic` (**the parameter value as given, e.g. `scan`, not the resolved `/scan`**), ages, counters, `clock_stalled`, `ignored_after_stall` |
| Consistency keys | `state` (CONSISTENT / SUSPECT / UNAVAILABLE), `reasons`, residual, accumulators |
| Clock keys | `state` (RUNNING / STALLED / NO_CLOCK), `wall_since_progress_s`, `stall_count`, `clock_events`, `last_clock_event` |
| Header stamp | simulation time: freezes when paused, jumps with the world; **not** usable for freshness |
| Command chain | `controller_server → /cmd_vel_nav → velocity_smoother (0.15 m/s, 0.5 rad/s, 0.5 s timeout) → /cmd_vel_smoothed → collision_monitor → /cmd_vel → ros_gz_bridge → CmdVelWatchdog (gz system plugin, 0.25 s simulation time) → /cmd_vel_guarded → DiffDrive`; docking_server remapped into `/cmd_vel_nav` |
| Fault isolation | injectors write only below `/rar_fault/` (parameter and resolved name checked); the faulted monitor reports on `/rar_fault/diagnostics` |

## 2. Architecture

- `rar_sim_bringup/safety_supervisor.py`: pure-Python decision engine (`SafetySupervisor.receive(report, wall)`,
  `evaluate(wall)`), deterministic, monotonic wall time only.
- `rar_sim_bringup/safety_supervisor_node.py`: ROS adapter, executable `rar_safety_supervisor`; one input topic, one
  output topic (default `/rar_supervisor/diagnostics`, status `rar_supervisor: decision`, `hardware_id` `shadow_mode`,
  keys `mode=SHADOW`, `enforcement=disabled`, state, reasons, triggers, `v_max_mps`, `w_max_radps`, `stop_required`,
  `diag_age_s`, `monitor_stamp_s`, recovery progress, input states, counters). Steady 0.05 s timer. `mode` other than
  `shadow` is refused at start-up. No velocity message type is imported.
- `launch/supervisor_shadow.launch.py`: independently launchable; no existing launch file was changed.

**Provenance.** Only statuses named `<expected_prefix>: <input>` are used; a sensor status only if its `topic` resolves
(relative names in the root namespace) to the configured topic. A live supervisor therefore ignores the faulted monitor
even under the same prefix. Statuses that fail the check count as missing.

**Freshness** is the report's **reception** time: the node converts the DDS reception stamp of each message to
`time.monotonic` (callback time minus the measured wait), so a backlog handled late after a stall of the supervisor
process keeps its old reception times and cannot make the diagnostics look fresh (review M1). Delays before DDS
reception (network, publisher side) are not covered. Task 11B.2: the stamp is CLOCK_REALTIME, which this WSL2 host steps
(~+2.9 s every 32 s); the conversion now uses `velocity_limiter.ReceptionClock` (offset history, oldest consistent
reception time), because with a constant offset a backward step during a stall made a queued backlog look fresh. A
report whose reception time fits no offset history is not accepted (`reception_unknown`); the status also reports
`realtime_steps` and `last_realtime_step_s`.

**Report handling** (`receive`): a report with an older stamp than the last one is ignored (`out_of_order`) unless the
monitor's `clock_events` increased (clock discontinuity → STOP and recovery) or its counters decreased (monitor restart →
STOP and recovery). A report with the **same** stamp while the clock is reported RUNNING is a duplicate: it is stored but
does not refresh the diagnostics watchdog (so a frozen clock that the monitor has not yet flagged ages out after 0.5 s);
a report that says STALLED or NO_CLOCK does refresh it (the monitor is alive and reporting the stall).

## 3. Policy

| Condition (latest fresh report) | Level | Reason codes |
|---|---|---|
| no report yet (start-up) | STOP | `AWAITING_DIAGNOSTICS` |
| no new report for > 0.5 s (wall) | STOP | `DIAGNOSTICS_STALE` |
| clock STALLED / NO_CLOCK / status missing | STOP | `CLOCK_STALLED`, `CLOCK_NOT_RUNNING`, `SIM_CLOCK_STATUS_MISSING` |
| clock discontinuity or monitor restart | STOP | `CLOCK_DISCONTINUITY`, `MONITOR_RESTARTED` |
| LiDAR or odometry STALE / INVALID / missing | STOP | `LIDAR_STALE`, `ODOM_INVALID`, `LIDAR_STATUS_MISSING`, … |
| LiDAR or odometry UNKNOWN for ≥ 0.25 s continuously, or in ≥ 30 % of the evaluations of the last 1 s (≥ 5 samples) | STOP | `LIDAR_UNKNOWN`, `ODOM_UNKNOWN` (otherwise `…_UNKNOWN_TRANSIENT`, informational) |
| IMU STALE / INVALID / missing, or UNKNOWN by the same rule | DEGRADED | `IMU_STALE`, … |
| consistency SUSPECT | DEGRADED | `YAW_RATE_INCONSISTENT` |
| consistency UNAVAILABLE for ≥ 1.0 s, or missing | DEGRADED | `CONSISTENCY_UNAVAILABLE`, `CONSISTENCY_STATUS_MISSING` |
| everything HEALTHY / CONSISTENT / RUNNING | OK | `OK` |

Why: LiDAR feeds the costmaps and the Collision Monitor, and odometry feeds localization and control, so without them the
existing safety layers lose their inputs (STOP). The IMU is not used by Nav2 in this stack; it is needed only for the
yaw-rate cross-check, and SUSPECT cannot tell which sensor is wrong, so both mean "continue slowly" (DEGRADED). UNKNOWN is
"not known healthy", never OK, but a single-record UNKNOWN was observed under load in Task 10B.1 without a data gap, so a
0.25 s grace (5 monitor periods) separates flicker from loss; STALE and INVALID already contain the monitor's own
timeouts and escalate at once.

**State machine**

| From | Input level | To |
|---|---|---|
| any | STOP | STOP_REQUIRED (next evaluation) |
| NORMAL, DEGRADED | DEGRADED | DEGRADED |
| RECOVERY_PENDING (after a DEGRADED episode) | DEGRADED | DEGRADED |
| NORMAL | OK (transients included) | NORMAL |
| DEGRADED, RECOVERY_PENDING after DEGRADED | OK and every input clean (no transient) | RECOVERY_PENDING; NORMAL once the evidence below is complete; any non-clean evaluation restarts it |
| STOP_REQUIRED, RECOVERY_PENDING after STOP | clock RUNNING, LiDAR and odometry HEALTHY (IMU / consistency may be bad) | RECOVERY_PENDING (zero envelope) while the evidence accumulates; when complete: NORMAL if everything has also been clean for 2 s, DEGRADED if a DEGRADED-level condition is present, otherwise keep waiting |
| STOP_REQUIRED, RECOVERY_PENDING after STOP | clock, LiDAR or odometry not clean (incl. a transient) | RECOVERY_PENDING, evidence restarts |

Review change (M2): the first version allowed only NORMAL to end a STOP episode, so a permanently bad IMU (or a dead IMU
at start-up, since the initial state is STOP) held the envelope at zero forever.

Recovery evidence, all three required: ≥ 2.0 s of wall time of continuously clean inputs (after a STOP: clean clock,
LiDAR and odometry), ≥ 20 new reports (advancing stamps; duplicates do not count; at 20 Hz the 2 s already implies about
40, so this bound only matters for slow or bursty monitors), ≥ 1.0 s of simulation-time progress (so a frozen clock can
never supply it). The engine judges the latest report at each evaluation; a report replaced between two evaluations is
counted as evidence without being judged (one monitor period). This is also the hysteresis: NORMAL can be left at once but entered at most once per
2 s, and never directly from DEGRADED or STOP_REQUIRED.

**Proposed envelopes** (outputs only): NORMAL 0.15 m/s / 0.5 rad/s (the existing velocity-smoother limits, i.e. no extra
restriction); DEGRADED and RECOVERY_PENDING after a DEGRADED episode 0.075 m/s / 0.25 rad/s (half; an engineering choice,
not derived); STOP_REQUIRED and RECOVERY_PENDING after a STOP episode 0 / 0 with `stop_required = true`.

**Thresholds and rationale**

| Parameter | Value | Basis |
|---|---|---|
| `diag_timeout_s` | 0.5 | 10 monitor periods; largest clock-change gap during monitoring under GUI load 0.26 s (Task 10C) |
| `unknown_grace_s` | 0.25 | observed flickers lasted one record (0.05 s) |
| `unknown_window_s` / `unknown_duty_max` | 1.0 / 0.3 | added after review (M4): runs just below the grace repeated at a high duty cycle escalate; one flicker in every ≥ 4 evaluations does not |
| `consistency_grace_s` | 1.0 | after a reset the consistency check needs ≥ 0.5 s of simulation time (≈ 0.7 s wall at RTF 0.7) |
| `recovery_s` / `recovery_min_reports` / `recovery_sim_s` | 2.0 / 20 / 1.0 | 4× the monitors' own persistence windows; simulation progress excludes a frozen clock |
| evaluation period | 0.05 s | the monitor's period |

## 4. Verification

**Unit tests** (`test_safety_supervisor.py`, 41 tests from 31 functions with parametrization; deterministic synthetic
timing, one report per 0.05 s): initial STOP; A clean → NORMAL after exactly 2.05 s, then 60 s with no further
transition; slow simulation (RTF 0.7, 0.2) recovers only after 1.0 s of simulation time; B SUSPECT → DEGRADED at the
next evaluation, envelope 0.075/0.25; IMU STALE → DEGRADED; C LiDAR STALE/INVALID, D odometry INVALID/STALE, E clock
STALLED/NO_CLOCK → STOP at the next evaluation; F publisher gone → STOP after (0.5, 0.55] s; E a frozen clock still
reported RUNNING (duplicates) → STOP after (0.5, 0.55] s; G recovery 2.05 s with a zero envelope after STOP and the
degraded envelope after DEGRADED; H single-record UNKNOWN flicker never leaves NORMAL, UNKNOWN for 0.25 s escalates
(0.30 s on the grid), SUSPECT/CONSISTENT alternating every period never reaches NORMAL, flicker during recovery restarts
it; I faults during recovery re-escalate; J missing statuses (each input), out-of-order old reports, duplicates, a delayed
backlog handled late with old reception times stays `DIAGNOSTICS_STALE`, a delayed burst received now restarts the
2 s recovery; after review also: recovery after STOP ends in DEGRADED while consistency stays SUSPECT, a dead IMU at
start-up gives DEGRADED (not a permanent STOP), a critical transient restarts recovery after STOP, repeated 0.2 s
UNKNOWN runs escalate by duty cycle; clock discontinuity and monitor restart → STOP and recovery; determinism;
configuration checks. **Node tests** (`test_safety_supervisor_node.py`, 6, including the reception-time conversion): with `use_sim_time` and no `/clock`, the
steady timer drives STOP → RECOVERY_PENDING → NORMAL (≥ 2.0 s), then STOP `DIAGNOSTICS_STALE` 0.45–1.2 s after the
fake monitor stops, decisions keep being published; a LiDAR status from `/rar_fault/scan` fails provenance (STOP,
`LIDAR_STATUS_MISSING`); relative topic names (`scan`) pass; `mode` other than `shadow` is refused; the node publishes
only its output (+ `/rosout`, `/parameter_events`); static check: no `cmd_vel`, `Twist` or `geometry_msgs` in the two
modules.

**Replay R** (pre-registered; the recorded Task 10C pause session `t10c_p01`, 542 arrays, read only;
`analysis/replay_t10c_p01.json`): **all met.** NORMAL 2.05 s after the first clean report; no other decision before the
pause; STOP_REQUIRED 0.518 s after the last clock change (`DIAGNOSTICS_STALE`: the frozen reports were duplicates; the
monitor's own CLOCK_STALLED would have come a few ms later), held until the resume; NORMAL 2.67 s after the clock moved
again; no NORMAL on an unclean report. **Defect found by the first replay attempt:** the live monitor reports its
`topic` key as given (`scan`), so the node's provenance check rejected every live sensor status; the first attempt
never reached NORMAL and crashed in the analysis before writing a result. Fixed (relative names resolve in the root
namespace) with a test; the replay was then run again unchanged. **After the review** the engine changed (M1, M2, M4);
the replay was re-run as a regression check (no longer an independent, pre-registered test, since it reuses the
session that shaped the design): the first post-review version **failed R1 and R4** (NORMAL after 3.75 s and 4.47 s,
because the consistency check's normal re-arming after a STOP sent recovery through DEGRADED;
`analysis/replay_t10c_p01_post_review.json`); after the fix (NORMAL only when everything was clean for 2 s, DEGRADED only
for a real DEGRADED-level condition) R1–R5 are met again with identical numbers
(`analysis/replay_t10c_p01_post_review_fix.json`).

**Gazebo demonstration D** (`t11a_d01`, pre-registered, run once, fingerprint `d768246164ea`;
`analysis/t11a_d01_analysis.json`): `sim_headless` at rest, the demo monitors and two shadow supervisors. **All of
D1–D4 met.**

| Event (faulted streams only) | Faulted supervisor | Latency (wall, from `/clock` reaching the start) | NORMAL after the end |
|---|---|---|---|
| LiDAR drop 25–27 s | STOP_REQUIRED `LIDAR_STALE` | 0.48 s (monitor's 0.5 s stale bound) | 2.28 s, via RECOVERY_PENDING |
| IMU bias +0.10 rad/s 33–37 s | DEGRADED `YAW_RATE_INCONSISTENT` | 0.57 s (the monitor's 0.5 s persistence) | 2.65 s |
| odometry corrupt 43–44 s | STOP_REQUIRED `ODOM_INVALID` | 0.10 s | 2.70 s |
| world paused 3.46 s | STOP_REQUIRED `DIAGNOSTICS_STALE` (both) | 0.56–0.57 s after the last clock change | 2.66–2.70 s after the clock moved |

**The demonstration ran with the pre-review engine (`d768246164ea`); it was not repeated with the final source.** The
live supervisor was NORMAL from start-up to the pause with no other decision (it ignored the `/rar_fault/*` faults),
no NORMAL decision occurred inside a fault window, both supervisors published only their own output topics, and
`/cmd_vel` had the same publishers before and after they started (none: no Nav2 in this session, so this passivity
check is weak; the node's own publisher list is the meaningful part). Shutdown: Gazebo was stopped through
`/server_control` (2.02 s, exited), but `ros2 launch` then escalated the `gz` process to SIGTERM and SIGKILL (the known
upstream teardown behaviour, Task 9 C7 family; not investigated here). The lint-only edits (line wraps, one unused
import) were made after the demonstration, followed by the review changes. The final source (`f8bebe4855cd`,
`results/task11a/final_source/`; pre-review records in `final_source/pre_review/`) passes 129 focused tests
(47 supervisor, 82 sensor) and the unit-only suite (`RAR_SKIP_SIM=1`): 322 tests, 0 failures, 27 skipped (simulation
tests); flake8 (E/W/F, 120 columns) clean on the new files; the replay on the final source meets R1–R5
(`analysis/replay_t10c_p01_final.json`).

## 5. Limitations and remaining trust issues

- **Shadow mode only.** No enforcement was tested; the envelope values are proposals. Nothing here is a safety guarantee,
  and nothing is a real-world claim.
- **Inherited frozen-evidence window:** for up to about 0.5 s after the clock freezes, monitor reports can still be
  HEALTHY/RUNNING; the supervisor's duplicate rule and the monitor's stall bound both need about 0.5 s. A pause shorter
  than that is not reported. The supervisor does not remove the Task 10C limitations (start-up false stalls are possible;
  two Task 10C checks were missed as worded). The Task 10C post-review fixes were included in this demonstration, but
  its monitors started after the clock was already running, so the NO_CLOCK path they fixed was **not exercised**
  (0 NO_CLOCK records; `stall_count` 1 = the pause); they remain validated by unit tests only.
- **False STOP risk:** a stall of the monitor process or of DDS delivery longer than 0.5 s gives `DIAGNOSTICS_STALE`; a
  stall of the supervisor process itself may too, depending on whether its timer or the queued callbacks run first (not
  tested); the false-alarm rate under load is unknown (one headless session; the Task 10B.1 load runs had no supervisor).
- The duplicate rule (equal stamps while RUNNING) matches the monitor's own clock-progress notion; it was not exercised
  near its limit (a real-time factor below about 0.006 at 0.003 s steps).
- **Escalation latency is the sum** of the monitor's detection (LiDAR stale 0.5 s, consistency persistence 0.5 s, clock
  stall 0.5 s) and ≤ 0.05 s here; the 0.25 s UNKNOWN grace adds to it for UNKNOWN-only faults.
- **Policy choices to review:** after a STOP the supervisor returns only to NORMAL (a remaining DEGRADED condition holds
  it in RECOVERY_PENDING with a zero envelope); the DEGRADED envelope (half speed) is not derived from any analysis;
  SUSPECT has no attribution.
- **Diagnostic trust:** provenance is by name and topic key only (no authentication); `sim_clock` and
  `yaw_rate_consistency` carry no topic key, so a second monitor with the same prefix on the same input topic would pass
  for those two; relative topic names are matched as root-namespace names; a monitor restart is detected only when its
  counters were non-zero; the diagnostics header stamp freezes with the clock, so liveness of the monitor itself
  rests on receipt time.
- One headless session at rest; not tested: motion, Nav2 running, GUI load, repeated pauses, real robots.
- The unit harness always evaluates right after each report; out-of-phase and multi-report evaluations are untested.
- The working tree mixes uncommitted Task 9–11A changes (the demo used the Task 9 `SimSession`); commit boundaries need
  care.

## 6. Task 11B: proposed enforcement integration (design only, not implemented)

**Placement.** One limiter **inside the existing chain**, between the velocity smoother and the Collision Monitor:
`velocity_smoother → /cmd_vel_smoothed → rar_reliability_limiter → /cmd_vel_limited → collision_monitor (input remapped to
/cmd_vel_limited) → /cmd_vel → watchdog → DiffDrive`. The limiter subscribes to the supervisor decision and to the one
input topic, and publishes exactly one output; it never publishes on `/cmd_vel`, so the Collision Monitor stays the single
owner of `/cmd_vel` and the actuator watchdog stays last. No second, competing velocity publisher exists.

**Priority** (most restrictive wins, enforced by order): emergency stop / watchdog zero (last stage) > Collision Monitor
(stop/slow polygons, after the limiter) > reliability limits (the limiter) > velocity-smoother limits > planner. The
limiter can only reduce speed: scale v and ω **by one common factor** so that |v| ≤ v_max and |ω| ≤ ω_max (separate
clamps would change the path curvature), output zero when `stop_required`; it never adds or reverses motion. The
Collision Monitor's input parameter (`cmd_vel_in_topic`, today `cmd_vel_smoothed`) would be the only change to the
chain. There is no separate emergency-stop component in this stack today; the last stage is the actuator watchdog,
whose 0.25 s timeout is in simulation time.

**Fail-closed.**
- Supervisor dies or its decisions are older than `decision_timeout` (proposed 0.25 s wall, 5 periods): the limiter
  outputs zero.
- Limiter dies: no message reaches `/cmd_vel_limited`; the actuator watchdog zeroes the drive after 0.25 s of
  simulation time (tested in Task 6.1 for the smoother, the Collision Monitor and the bridge, **not** for a limiter).
  What the Collision Monitor publishes when its input stops (it has `stop_pub_timeout: 2.0`) must be checked first:
  proposed, not verified.
- Monitor publishers disappear: the supervisor already decides STOP after 0.5 s (`DIAGNOSTICS_STALE`).
- The limiter forwards a command only if the command itself is fresh (≤ the smoother's 0.5 s) and it never re-sends an
  old command on a decision change.
- Its decisions and command freshness must be judged on wall time for liveness, because a paused simulation clock must
  not keep an old "NORMAL" alive.

**Command freshness.** The limiter is event-driven on `/cmd_vel_smoothed` (no timer re-publishing), so it adds no
staleness; downstream timeouts are unchanged.

**Tests required before enforcement is enabled.**
1. Unit tests of the limiter (common-factor scaling, zero on stop, zero on stale decision, never increases magnitude).
2. Graph checks: exactly one publisher per stage, `/cmd_vel` only from the Collision Monitor (the existing test
   harnesses that publish `/cmd_vel` directly, e.g. `scenario_probe.py`, `watchdog_experiment.py`, bypass the limiter by
   design and must not run in these checks).
3. A deceleration check: a STOP decision zeroes the command without the smoother's deceleration limit (abrupt stop).
4. Kill tests (SIGKILL of supervisor, limiter, monitor) with the stop measured at the actuator (`/cmd_vel_guarded`) and on
   ground truth, reusing the Task 6.1 harness.
5. A supervisor-process stall test (callback backlog) and fault-injection runs during Nav2 navigation with pre-registered stop distances.
6. A negative control (enforcement off) and a no-fault false-stop rate over a pre-registered number of runs, including
   GUI load.
7. Pause/resume during motion.

**Evidence boundary.** All of this would be **simulated** fail-safe behaviour: simulated sensors, simulated clocks,
DDS on one machine. On a physical robot the chain needs hardware-level stop and watchdog paths, real sensor failure
modes, timing on the target computer and a safety assessment; none of that follows from these simulation results.

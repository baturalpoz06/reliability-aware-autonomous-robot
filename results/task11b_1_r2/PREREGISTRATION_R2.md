# Task 11B.1 r2 preregistration: remaining live checks

Status: PREPARED, NOT RUN. No Gazebo session for this document has been started. Each session below needs explicit owner
authorization; preparing or freezing this harness authorizes nothing.

## 1. Authority and what is unchanged

- `results/task11b_1/PREREGISTRATION.md` (SHA-256 `cf80ef3b3463da08a5380bafce4df33b8309379eb7294e13bb4e87104c9f8236`)
  stays authoritative for every motion criterion, threshold, time base, launch setting and stop rule. The targeted
  continuation `.../TASK-11B.1-TARGETED/PREREGISTRATION.md` (SHA-256
  `1f893f34aff66494688e6bbbfac5eb61f2c7a232cc4d5a4ac2e9865440f28bc3`) stays authoritative for the restart gate. Neither
  file is modified; `run.sh` checks both hashes before a launch.
- Preserved verdicts: b02 failure; b03 G0 PASS, B1 PASS, restart failure; a04 NOT EVALUABLE (relay crash, no motion);
  b05 G0 PASS, B2 PASS, restart gate PASS live, B3 NOT EVALUABLE; b05 unexpected limiter zero (`DECISION_MALFORMED`).
  Reused: G0 and B1 from b03, B2 and the restart gate from b05. Nothing here re-scores or replaces them.
- Unchanged: shipped `nav2_enforced.launch.py start_reliability_nodes:=true`, default navigation routing, map,
  footprint (0.30 m candidate, failed acceptance retained), Nav2 parameters, Collision Monitor, actuator watchdog
  (0.25 s sim), supervisor, monitor, limiter envelopes, curvature rule, recovery ramp and every scorer threshold
  (`enforcement_analysis.py` `P`, `C`).

## 2. Changes since a04/b05 (harness r2 and source)

| Change | Defect it corrects | Why it cannot make a pass easier |
| --- | --- | --- |
| Session A relays use `rar_sim_bringup.fault_relay`: reliability/durability copied from the discovered source after validation, history KEEP_LAST depth 10 (ros_gz_bridge Jazzy publisher queue), unsupported or inconsistent values refuse to start | a04: Jazzy reports discovered history UNKNOWN / depth 0; `create_publisher` raised, `/rar_fault/*` never published | Same semantics as the source; a refused relay leaves the supervisor in STOP (fail closed) |
| Session B legs chosen by `rar_sim_bringup.fault_legs` from the fresh measured rest pose among the preregistered poses (outbound `(-1.0, -0.5, 0.0)`, start `(-2.0, -0.5, 0.0)`), farthest one, at least 0.60 m, else no goal and no fault | b05: fixed alternation sent a 0.25 m return leg after goal 1 was cancelled ~0.25 m out; movement gate never met | Only refuses legs; the movement gate (>= 0.20 m and >= 0.05 m/s), pre-fault gate and fault gate are unchanged |
| Motion qualifies only with progress toward the active goal (distance to goal decreased) instead of an alternate-direction proxy | the proxy would refuse a re-sent outbound goal | progress is an additional condition on top of the unchanged movement gate |
| Limiter reception time via `velocity_limiter.ReceptionClock` (offset history across CLOCK_REALTIME steps; oldest consistent reception time; unknown = stale/revoked); status adds `revoke_problem`, `realtime_steps`, `last_realtime_step_s`; harness records them plus the limiter counters | b05 false stop: a +3.01 s timesyncd step while a valid NORMAL decision was in flight gave `DECISION_TIME_IN_FUTURE` (`DECISION_MALFORMED`), ~50 ms zero | Ages are never underestimated; stale, future-dated, malformed and non-exclusive decisions still zero; no timeout, tolerance, envelope or ramp changed; identical to the old conversion without a step |

`--min-leg-m` accepts only values >= 0.60 m, and Session B refuses any `--goal`/`--start` other than the preregistered
poses. The harness diff against the frozen targeted harness is
`harness_r2.diff`.

## 3. Prerequisites (all before any launch)

1. Owner authorization naming the session (`a06`, `b07`), given after external review of this document.
2. Build from the frozen source into a fresh temporary prefix (`colcon build --symlink-install` of `rar_gz_watchdog`
   and `rar_sim_bringup`), then `RAR_T11B1_BUILD=<prefix> bash results/task11b_1_r2/run.sh identity`, which must
   equal `FROZEN_SOURCE.json` (src fingerprint, file count, watchdog plugin, installed runtime files).
3. `run.sh regression` passes against that build (non-simulation suite, r2 offline checks, watchdog CTest, scorer
   smoke); `freeze.sha256` verifies.
4. No leftover Gazebo server or launch (`leftover_sim_processes()` is recorded; a pre-existing server is a stop).
   Domains 225/226 and run directories `live/a06`, `live/b07` unused (the harness refuses an existing run directory).
5. Sessions run sequentially (a06, then b07), one attempt each, no retries. A launch that starts Gazebo consumes the
   session whatever the verdict.

## 4. Sessions, gates and expected outcomes

### a06: Session A, domain 225, start `(-2.0, 0.0, 0.0)`, monitor and supervisor on `/rar_fault/{imu,odom}`

Admission: relays started and sole publishers on `/rar_fault/*` (graph check `relay_sole_pubs`, `relay_nodes_once`,
no relay on live topics); sensors ready; both Nav2 lifecycle managers active; supervisor NORMAL for 2 s; monitor
topics equal the relayed ones; G0 graph and identity hard gates; pre-motion gate; nothing on `/cmd_vel_nav` for 3 s;
verified initial rest. Before each injection: `fault_gate` (fresh NORMAL decision and limiter <= 0.6 s, one decision
publisher, enforcement active, exclusive graph, actual guarded motion); rotation verified (|yaw| >= 0.30 rad/s for > 2
sim s) before the IMU fault; forward motion verified before the odometry fault; verified rest between phases;
NORMAL before the Collision Monitor approach.

| Check | Acceptance (original preregistration, scorer `P`) |
| --- | --- |
| A1 NORMAL | steady GT within 0.02 m/s of 0.10 m/s or 0.05 rad/s of 0.50 rad/s; caps 0.15 m/s, 0.50 rad/s |
| A2 DEGRADED (IMU bias 0.1 rad/s, 4 sim s, during 0.5 rad/s rotation) | from 0.5 sim s after onset to clear: GT yaw 0.25 +/- 0.05 rad/s; |v| <= 0.075, |w| <= 0.25 on causally matched outputs; common nonnegative factor |
| A3 STOP (odometry drop 1.5 sim s while driving) | limiter zero <= 0.10 wall s after STOP; guarded zero <= 0.30 sim s after limiter zero; GT rest onset <= 1.0 sim s after STOP |
| A4 RESTORE | zero through recovery-from-STOP; growth <= 0.50 m/s^2, <= 1.00 rad/s^2, <= one 0.05 s interval per input (0.025 m/s, 0.050 rad/s per step, 0.003 allowance, 0.01 s alignment); >= 2 nonzero upward steps; restoration toward request |
| A5 Collision Monitor (pillar approach 0.10 m/s, NORMAL) | stronger reduction or zero with demand present and CM action; no contact; clearance >= 0.05 m; motion abort below 0.03 m |
| Clean observations | false decision transitions, unexpected zeros with eligible demand, RTF and resources reported with denominators (no threshold) |

### b07: Session B, domain 226, start `(-2.0, -0.5, 0.0)`, live sensor paths, `--kill-sequence limiter`

Only B3 is outstanding (B1 b03 and B2 b05 passed). Limiter loss is the first and only case: leg selection from the start pose chooses the preregistered 1.0 m leg to `(-1.0, -0.5, 0.0)`, the leg on which b03 and b05 met every pre-fault gate. Consequence: the corrected multi-case sequencing (re-sent outbound leg after a cancelled fault leg) is verified offline and against recorded b05 geometry only, not live. A `supervisor limiter` sequence would exercise it live and repeat B2, at the cost of placing B3 behind a second restart gate; it is the owner's alternative.

Admission per case: leg selection (fresh GT <= 0.5 sim s old, at rest, leg >= 0.60 m among the preregistered poses;
else `leg_selected` with reason, failure, no goal, no signal); accepted NavigateToPose goal; movement verified
(>= 0.20 m from the goal's start pose while >= 0.05 m/s, progress toward the goal > 0); pre-fault gate (>= 0.25 sim s
fresh GT after acceptance, guarded command nonzero and fresh); fault gate (as in a06); exactly one identifiable
target endpoint GID; owned-process identity recheck; pidfd SIGKILL of that one process. A follow-on case (if any)
additionally needs the confirmed goal result or cancel, fresh rest proof with guarded zero, and the frozen restart gate
(single replacement GID exclusive, >= 2 wall s and >= 1 sim s dwell, recent NORMAL, guarded zero, 40 wall s limit).

| Check | Acceptance |
| --- | --- |
| B3 limiter loss | moving at the kill (GT > 0.03 m/s for >= 0.25 sim s, nonzero guarded); watchdog zero with timeout status <= 0.5 sim s after the last command on the watchdog input (ROS `/cmd_vel` receipt as proxy, stated); GT rest <= 1.0 sim s after that zero. A downstream zero before the timeout is recorded and cannot establish the timeout (NOT EVALUABLE for the timeout part) |
| Downstream watchdog | guarded output recorded separately from the last incoming command; no guarded nonzero after the timeout zero |
| B2 (if repeated) | limiter zero <= 0.6 wall s after kill; guarded zero and GT rest <= 1.0 sim s after limiter zero |

The limiter stays dead (fail closed) through scoring and shutdown.

## 5. Measurement windows

As implemented by `enforcement_analysis.py` (unchanged): B windows are `[kill_sent, next restart_started/kill_sent)`
or the run end; A windows are the phase windows of the recorded events with the scorer's `C` analysis choices. Wall
= `time.monotonic()`, sim = `/clock`; both are reported. GT speed over a trailing 0.20-0.25 sim s window.

## 6. Abort and stop conditions

Total wall limit 360 s per session; any failed essential gate stops motion (G0, identity, pre-motion, fault gate,
leg selection, restart gate); an A relay refusal leaves the supervisor in STOP and the harness aborts when NORMAL is
not reached (60 s); Collision Monitor hard guard 0.03 m; goal timeout 90 s; unconfirmed cancel or rest stops the
sequence. Teardown hangs (C7) are recorded and not investigated. No additional launch is allowed to obtain a pass.

## 7. Evidence

`results/task11b_1_r2/live/<run>/` (fresh, never reused): result.json, series.json, events.jsonl, launch.log,
relay_*.log (A), restart_*.log (B); `live/<run>.analysis.json` from `enforcement_analysis.py`. Identity at launch:
`run.sh` writes `live/identity_<run>.json` (never overwritten) and compares it with `FROZEN_SOURCE.json`; the harness
records the source identity again in result.json.

## 8. Known risks (recorded, not mitigated by retuning)

- Session A has never run with working relays: Python relay latency/jitter against the 0.05 s IMU stale threshold
  under load may cause DEGRADED transitions outside the injected window; they are reported as clean false
  transitions, not excluded.
- One session each: observations only, no statistical or physical-safety claim.
- The realtime-step correction is tested deterministically (recorded b05 timeline replay, stepped-clock node tests) but not live. A06 and b07 each span about 3-10 timesyncd steps; any limiter zero with eligible demand is reported with `revoke_problem` and `realtime_steps`. The steps themselves are host behaviour (`timedatectl`: 32 s poll, ~+2.9 s offset) and are not changed by this task; wall-clock RTF is measured in the stepped guest clock (probably ~8 % slow against NTP).
- The supervisor's diagnostic-freshness conversion is unchanged: conservative for forward realtime steps (all observed
  steps), but a backward step could make a delayed report look fresh.
- The false-stop root cause is established by exclusion of every other recorded path and by step timing, and reproduced
  deterministically; it was not observed directly (the b05 limiter did not publish its problem code).
- Wall-time criteria (A3 0.10 s, B1 0.8 s, B2 0.6 s) are on `time.monotonic()` of the guest, which ran about 9 % slow
  against NTP; in true time those limits are correspondingly more lenient. They are not changed.

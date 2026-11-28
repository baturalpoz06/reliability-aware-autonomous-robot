# Task 11B.1 r2 live validation: a06 and b07 (26 November 2026)

**Task 11B.1 status: PARTIAL (not complete).** A1 is NOT EVALUABLE and A5 is FAIL as scored by the unchanged scorer.

## Identity
- Source (frozen and verified at preflight and by `run.sh` before each launch): `src_fingerprint`
  `11a2ed41ef85982dc7f6b5f526ccc9545c9ce248f394285c9b21501182328344` (83 files), HEAD `0dcb6f0` (dirty), watchdog plugin
  `29b3378bfc242c52bf13c1e7e8f6515684211f3868e410ed82bb34648ea651f6`.
- Harness `tools/enforcement_validation_r2.py` `d23c55bc…c4c88a`; `PREREGISTRATION_R2.md` `b2bb7b34…b063c`;
  `freeze.sha256` `0fb6bf70…f5dc5` (verified). Build `/tmp/rar-task11b1r-build.Ly8bFXY8` (temporary).
- Launch-time identities: `live/identity_{a06,b07}.json`. Operator logs: `live/operator_{a06,b07}.log`. Scores:
  `live/{a06,b07}.analysis.json` (unchanged `enforcement_analysis.py`).
- Host conditions: an unrelated project process held ~2.3 GB RSS and ~1.1 CPU; ~2.7 GB memory available at launch.
  Guest clock: timesyncd steps CLOCK_REALTIME by ~+2.93 s every ~32 s. Monotonic wall times are therefore probably
  ~9 % slow against NTP: they are not externally calibrated.

## a06: Session A, domain 225 (wall 10:17:27–10:18:33 local)
No harness failures, clean SIGINT teardown. Both relays forwarded with KEEP_LAST 10, RELIABLE, VOLATILE (discovered
history UNKNOWN/0). IMU: 8691 passed, 794 biased; odometry: drop window applied.

| Check | Verdict | Key measurements |
| --- | --- | --- |
| G0 graph | PASS | |
| A1 NORMAL | NOT EVALUABLE | Rotation tracking PASS: GT 0.500 rad/s, error 0.000, 21 points. Caps PASS: 827 samples, max 0.10 m/s / 0.50 rad/s. Forward tracking: the scorer's steady window (drive start + 1.0 s = sim 32.347) begins after the odometry fault at 32.016, because the harness injects as soon as forward motion is verified. The window is empty, so not evaluable |
| A2 DEGRADED | PASS | fault → DEGRADED 0.550 s wall / 0.579 s sim; first matched output 0.002 s after envelope; 120 samples, 0 violations, max \|w\| 0.25; steady GT yaw 0.250 rad/s (59 points) |
| A3 STOP | PASS | fault → detection 0.186 s wall; STOP → limiter zero 0.002 s wall (limit 0.10); limiter zero → guarded zero 0.045 s sim (limit 0.30); STOP → rest onset 0.318 s sim (limit 1.0); 0.034 m from fault, 0.008 m from STOP |
| A4 RESTORE | PASS | zero held 3.85 s wall through recovery (78 samples, 0 nonzero); ramp after STOP 5 upward v steps of ~0.025 m/s; after DEGRADED 6 upward w steps of ~0.05 rad/s |
| A5 Collision Monitor | **FAIL** | Clearance PASS (min 0.241 m, no contact, guard not tripped). Reduction PASS (85 reduced, 17 zero with demand). `cm_action_consistent` FAIL: the first counted reduction (sim 40.83) precedes the first reported CM action (FootprintApproach, sim 41.733) |

Post-hoc observation for A5 (not a verdict change). The raw series show CM output equal to the limiter output sample
for sample through the restoration ramp (0.025 → 0.100 m/s). The real CM reduction starts at wall 3278.213, about sim
41.69–41.74, coincident with the reported FootprintApproach. The scorer's first "reduction" (CM 0.050 vs limited 0.075)
pairs a CM sample with the following, larger ramp sample: a recorder-pairing artefact of the frozen scorer during the
ramp. The preregistered verdict stays FAIL.

Clean observations (28.8 s wall / 28.7 s sim, clean RTF 0.997, overall RTF 0.936–1.020):
- 0 false decision transitions, 0 non-NORMAL decisions, 0 monitor non-healthy samples;
- 0 unexpected limiter zeros with demand;
- 19 CM zeros with limited demand, all in the approach;
- `revoke_problem` empty in all 1033 limiter samples.

The limiter counted 2 realtime steps (+2.931 s) without revocation: one at startup before motion, one inside the
odometry-fault window.

## b07: Session B limiter loss, domain 226 (wall 10:19:43–10:20:17 local)
No harness failures. Leg selection chose the preregistered 1.0005 m leg to (-1.0, -0.5, 0.0). Movement verified at
0.2006 m, 0.128 m/s, progress 0.200 m. Fault gate passed. One target GID. pidfd SIGKILL of the limiter (pid 149188) at
wall 3371.832 / sim 9.177; process gone 0.000 s; other nodes unchanged.

| Check | Verdict | Key measurements (sim unless stated) |
| --- | --- | --- |
| G0 graph | PASS | |
| B3 limiter loss | PASS | Motion at kill: 0.133 m/s, -0.048 rad/s, guarded command 0.03 s old. Last watchdog-input command (ROS `/cmd_vel` receipt proxy) 9.183; watchdog timeout zero 9.510, 0.327 s after it (limit 0.5; lower bound 0.075); kill → guarded zero 0.333 s. Rest onset 9.825, 0.315 s after the zero (limit 1.0), confirmed 10.075; kill → rest onset 0.648 s. Kill → rest: path 0.056 m, \|yaw\| 0.0138 rad; zero → rest 0.0083 m |
| Watchdog | PASS (in B3) | Zero by `timeout`, no downstream zero before the timeout. Last nonzero guarded output 9.258 (Gazebo input t_last_input 9.189). The limiter stayed dead through teardown |
| B1, B2 | not run (by design) | |

Clean span: 10.65 s wall / 10.54 s sim, RTF 0.936–1.018; 0 false transitions, 0 unexpected zeros. One +2.930 s
realtime step during clean driving (between goal sent at wall 3369.199 and movement verified at 3371.784) was counted by
the limiter (`realtime_steps` 1) with no revocation and no zero. This is one instance. The pre-fix code was hit by about 4 %
of step placements, so it does not prove the false stop is eliminated.

## Task 11B.1 acceptance (original preregistration)

| Criterion | Verdict | Evidence (source) |
| --- | --- | --- |
| G0 enabled launch graph | PASS | b03, b05 (pre-fix source, historical); a06, b07 (final r2 source) |
| A1 NORMAL | NOT EVALUABLE | a06 (final) |
| A2 DEGRADED | PASS | a06 (final) |
| A3 STOP | PASS | a06 (final) |
| A4 RESTORE | PASS | a06 (final) |
| A5 Collision Monitor | FAIL (scored) | a06 (final) |
| B1 monitor loss | PASS | b03 (historical, pre-fix limiter) |
| B2 supervisor loss | PASS | b05 (historical, pre-fix limiter) |
| B3 limiter loss + watchdog | PASS | b07 (final) |

Remaining limitations:
- Multi-case goal sequencing is validated offline only.
- B1/B2 predate the limiter clock fix.
- The supervisor keeps the old reception conversion: a backward step can make a queued report look fresh; low
  severity, only forward steps observed.
- Every result is a single session in simulation; no statistical or physical-safety claim.

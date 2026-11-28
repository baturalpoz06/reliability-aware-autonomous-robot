# Task 11B.2: supervisor clock hardening, limiter shutdown, combined B1/B2 (b09), benchmark readiness

## Source and tests
- **Production change:** `src/rar_sim_bringup/rar_sim_bringup/safety_supervisor_node.py` only (`ReceptionClock` and
  `clock_pair` reused from the limiter; inconsistent-time reports are not accepted; three new status keys). Docs:
  `docs/SAFETY_SUPERVISOR.md`, `docs/VELOCITY_ENFORCEMENT.md`. Tests: 6 new tests in `test_safety_supervisor_node.py`.
- **Defect reproduced, then prevented:** on the old node, a -2.93 s step during a 1.5 s supervisor stall with the
  monitor dead gave NORMAL on 1.2 s-old evidence (stall test and recovery test). On the new node it gives STOP
  (DIAGNOSTICS_STALE, diag age 1.2 s). The new tests also cover a forward step, steps in flight during clean reporting,
  monitor loss (STOP 0.50–0.55 s, unchanged), immediate STOP on unhealthy content, recovery gates after a stall
  (at least 2.0 s), and inconsistent stamps.
- **Regression (`regression.log`):** non-sim suite 387 passed, 0 failed, 27 skipped; r2/r3 offline checks 16 passed;
  watchdog CTest 3/3; scorer smoke OK.
- **Identity:** `FROZEN_SOURCE.json`: src `be08899528756ae324447f4c2577127fc9755e70e1b7dc7d147b98f279ec1efa`
  (83 files), watchdog `29b3378b…51f6`. Harness `tools/enforcement_validation_r4.py` `707f56a1…8c12` (r3 plus recording
  of `reception_unknown`). Scorer r3 `results/task11b_1_r3/tools/enforcement_analysis_r3.py`. `freeze.sha256`
  `c4b6ffe3…768b`.

## Limiter shutdown hang (a08)
- **Not reproduced:** 0 of 30 ROS-only SIGINT runs (fake decisions and commands; publishers either kept running or
  vanished at the signal; mean exit 0.21 s; scratch evidence only).
- **Frequency:** 1 of 9 earlier recorded enabled-node teardowns (a08 only), and b09 exited cleanly.
- **Mechanism, by design:** `main()` ignores SIGTERM during `destroy_node()`, so a stalled cleanup always ends in the
  launch's SIGKILL, bounded at 15 s.
- **Status:** root cause not established; no change made. No motion effect (Gazebo is stopped first; without the
  limiter no command passes, and the watchdog zeros).

## b09 (Session B, domain 226, `--kill-sequence monitor supervisor`; wall 10:45:25–10:46:27 local)
No harness failures, and teardown was clean: the limiter "finished cleanly", 0 escalations.

| Check | Verdict | Measurements |
| --- | --- | --- |
| G0 | PASS | |
| B1 monitor loss | PASS | moving 0.134 m/s at kill; kill → STOP (DIAGNOSTICS_STALE) 0.512 s wall (limit 0.8); STOP → limiter zero 0.001 s (limit 0.10); kill → rest 0.856 s wall (limit 1.5); guarded zero sim 9.624, 0 nonzero after |
| Restart and recovery | PASS (gate) | single replacement GID, released 13.17 s after relaunch, dwell 2.19 s; second leg verified (0.200 m, 0.127 m/s, progress 0.198 m) |
| Multi-case sequencing | observed live | after B1 the robot rested at about 0.30 m out; legs 0.704 m (outbound) vs 0.296 m (start), so the outbound goal was re-sent |
| B2 supervisor loss | PASS | moving 0.129 m/s; kill → limiter zero 0.251 s wall (limit 0.6); last decision → limiter zero 0.204 s; limiter zero → guarded zero 0.036 s sim; → rest 0.342 s sim (limit 1.0) |
| B3 | not run (b07 PASS) | |

Observations:
- **Clean spans before the faults:** 0 false transitions and 0 non-NORMAL decisions.
- **Scorer zero flag:** the scorer reports 17 "unexpected" limiter zeros with demand. All are `DECISION_STALE`, after
  the supervisor was killed for good (no restart, by design), with residual demand of about 0.010 m/s. They are
  intended fail-closed zeros: the scorer's clean span resumes 1.04 s after the kill while the supervisor stays dead.
  This is a classification limit of the scorer, not a false stop.
- **Clock and revocations:** limiter and supervisor each counted 2 realtime steps; `revoke_problem` empty;
  `reception_unknown` 0.
- **RTF:** 0.935–1.016.

## Applicability of acceptance results
| Criterion | Evidence | Source |
| --- | --- | --- |
| G0, B1, B2 | b09 | final 11B.2 source |
| A1, A5 | a08 | previous source (pre-11B.2 supervisor) |
| A2–A4 | a06 | previous source |
| B3 + watchdog | b07 | previous source |
| B1, B2 (historical) | b03, b05 | pre-11B.1 source; superseded by b09 |

The A and B3 sessions ran on the pre-11B.2 supervisor. Without realtime steps its reception times are identical (the
changed code is the shared, unit-tested `ReceptionClock`), so the conclusions carry over; those runs did not exercise
the new source.

## Benchmark readiness
- **Verdict: ready to design and preregister the comparative reliability benchmark.** Every Task 11B.1 criterion has a
  PASS, no known defect remains on the motion-safety path, and the monitor, supervisor and limiter loss paths are
  verified on hardened code.
- **Not yet established:**
  - a false-stop rate under load (one to three minutes of clean driving per session only);
  - statistical confidence (single sessions);
  - external clock calibration (guest monotonic about 9 % slow against NTP).
- **Known limitations:**
  - delays before DDS reception are not covered;
  - provenance by name only, so direct publishers could bypass the chain;
  - the watchdog runs on simulation time;
  - the limiter teardown hang root cause is unknown (bounded by SIGKILL);
  - the scorer's clean-span exclusion after a permanent kill is too short.
- **For the benchmark design:** preregister false-stop and goal-success outcomes with denominators, use a scorer whose
  clean-span exclusion covers permanently failed components, and keep enforcement opt-in. Benchmarks are not started.

# Task 10B run notes (append-only)

- **t10b_i01** (2026-10-30, the single simulation run; fingerprint `27367f4281e3`): completed, clean shutdown (Gazebo
  stopped through `/server_control` in 0.66 s, both launches `sigint`, no escalation, no leftovers).
- **E1 missed its lower bound.** First CLOCK_STALLED record 1.902 s (live) and 1.999 s (faulted) after the pause was
  *confirmed*; pre-registered 2.0–2.6 s. The `gz service` pause call blocked the recorder for about 2.5 s and took
  effect about 0.04 s before it returned (monitor stamps froze at t = 30.417 s), so the anchor "confirmation" lies after
  the actual clock stop. The 2 s stall threshold is measured by the monitor against its last observed progress. Reported
  as missed; nothing re-run or retuned.
- **Motion timeline differed from the pre-registered "≈" times.** `rar_move` start-up took about 2.4–3.7 s, so the
  recorded motion was rotation 14.36–20.23 s and arc 23.69 to about 28.4 s. Consequences: the IMU-bias window (14–17)
  began 0.36 s before the rotation; the odometry-offset window (20.5–22.0) fell while the robot was at rest; the IMU-stuck
  window (23.0–24.5) began at rest and overlapped the start of the arc. Fault windows themselves were as scheduled.
- **Recording gaps (offline data).** The recorder is single-threaded and was blocked during the `gz service` calls
  (sim 27.97–30.24 s, which includes the end of the arc) and the two refusal attempts (33.41–34.45, 35.10–36.07 s); it
  also dropped some best-effort IMU messages (6765 recorded against about 7750 expected). The offline replay therefore
  never saw the arc's stop transient, which the online monitor did see (|r| = 0.0905 rad/s for about 0.1 s at t ≈ 28.5,
  no SUSPECT). The offline clean-replay maximum (0.009 rad/s) is biased low for that reason.
- **Source after the run:** three lint-only edits (a comment line shortened in `sensor_faults.py`, an unused variable in a
  test, a test comment shortened); final fingerprint `bc129622f83d` (`final_source/`). No logic changed after the run.

## Post-review corrections (2026-10-30, after the verification review; earlier entries kept as written)

Recomputed from `run/t10b_i01.json` and `run/launch_sim_t10b_i01.log` (no new run):
- **Arc end and recording gap (corrects "arc 23.69 to about 28.4 s" and "blocked during the `gz service` calls").** `/odom`
  shows a steady 0.3 rad/s up to 27.97 s; `rar_move --duration 6` runs 6 s of `/clock` from its first command, and the
  actuator watchdog logged its timeout after the arc at sim 30.075 s, so the arc ended at about 29.8 s, inside the gap.
  Before the pause, `integration_run.py` first waits for both `rar_move` processes and only then calls `gz service`, so
  most of the 27.97–30.24 s gap is that wait, not the service call.
- **The 0.09 rad/s excursion (corrects "the arc's stop transient").** It happened mid-arc: r = −0.0137, −0.0905, −0.0720,
  −0.0367 rad/s at stamps 28.47–28.62 s, identical on both monitors. Cause unknown; the watchdog logged no timeout
  between 20.445 and 30.075 s.
- **E1 anchor (corrects "about 0.04 s before it returned").** All consistency rows stamped 28.017–30.417 were processed
  in one queued burst 0.001–0.039 s after the anchor, so the freeze time is not measurable from the recorder; from the
  2 s stall threshold it was about 0.1 s before the anchor (inference). The sub-0.1 s recovery values are below the
  recorder's resolution; only the ≤ 1.0 s / ≤ 1.5 s bounds are supported.
- **E1/E4 consistency during the pause.** The live consistency status stayed CONSISTENT (stamp 30.417) for 1.85 s after
  the anchor and turned UNAVAILABLE at 1.902 s. UNAVAILABLE rows after startup: 43 during the pause and 18 within 0.5 s
  after resume, not "all inside the pause".
- **Motion state of the faults.** Every onset (online and offline) was detected at rest or at motion onset; offline S5 was
  detected at 14.2 s, before the rotation began at 14.36 s. SUSPECT was held during rotation (14.6–16.95 s, 47/47 rows).
- **`run_t10b_i01_times.txt`** (unlabelled): line 1 = run start, line 2 = run end (UTC, matches the JSON write time
  09:01:53Z).
- **Pre-registration provenance:** the pre-amendment file was not kept separately, so its hash (`1a1b224c…`) cannot be
  re-verified; the hash log is self-recorded.

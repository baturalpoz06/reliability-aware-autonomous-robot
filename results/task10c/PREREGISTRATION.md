# Task 10C pre-registration (written before any Task 10C simulation run)

Source under test: the Task 10C monitor (`sensor_health.py`, `sensor_consistency.py`, `sensor_health_monitor.py`; the
source fingerprint is recorded in the run JSON). Defaults: `clock_stall_wall_s` 0.5 s, `clock_stall_min_evals` 2,
`publish_period_s` 0.05 s (steady timer), Task 10A/10B thresholds unchanged. Simulation only; nothing commands the robot.

## A. One Gazebo session (`t10c_p01`, run once)

`sim_headless.launch.py` (no Nav2, no GUI) plus one `rar_sensor_health` node on the live topics. The recorder (a separate
process) logs every `/diagnostics` array and every `/clock` message with its `time.monotonic` receipt time. Robot at
rest. Timeline: wait until simulation time ≥ 15 s and the monitor reports all sensors HEALTHY and consistency
CONSISTENT for ≥ 2 s; pause the world (`gz service /world/default/control`, `pause: true`, sent from a separate process
so the recorder keeps spinning); hold 4.0 s of wall time; resume; observe 6 s; stop.

Anchors: **A1** = recorder wall time of the last `/clock` message whose value advanced before the pause; **A2** = wall
time of the first diagnostics array carrying the final frozen header stamp. Recorder receipt times include delivery
delay; both anchors are reported.

Expected:
- **E1 detection:** the first `sim_clock` record with state STALLED (level ERROR, reason CLOCK_STALLED) arrives
  0.45–0.80 s after A1 (bound 0.5 s + up to 2 evaluation periods + delivery; the lower end allows A1 to lag the
  monitor's last clock change).
- **E2 consequences:** from that record until the resume no sensor is HEALTHY and the consistency status is never
  CONSISTENT; within 0.1 s of wall time after the first STALLED record all three sensors are UNKNOWN with reason
  CLOCK_STALLED and consistency is UNAVAILABLE with reason CLOCK_STALLED.
- **E3 publication while frozen:** at least 60 diagnostics arrays are received during the 4 s pause (80 expected at
  0.05 s), all with the same frozen header stamp.
- **E4 resume:** `sim_clock` RUNNING within 0.3 s of wall time after the first advancing `/clock` message after the pause;
  each sensor's first HEALTHY record after the resume shows at least 2 more valid messages than its last record before
  the resume (fresh observations, not frozen ones); consistency CONSISTENT again within 2.0 s of wall time, and not
  before 0.5 s of simulation time after the resume (new residuals, `persist_off_s`).
- **E5 no false stall:** no STALLED record outside [A1, resume + 0.3 s]; no SUSPECT anywhere.
- Reported, not gated: how long the sensors were still HEALTHY and consistency CONSISTENT on frozen evidence before
  detection (expected ≤ 0.8 s after A1); whether Gazebo keeps publishing `/clock` (repeated values) while paused.
- Shutdown outcome separately; a Gazebo teardown hang (Task 9 C7) is not a functional failure.

A missed expectation is reported as missed, not re-run away. No parameter is changed after seeing data.

## B. Offline replay of recorded clock timing (supplementary, no simulation)

The `/clock` receipt series of Task 10B.1 runs `t10b1_r01` and `t10b1_r02` (recorded every fifth message with
`time.monotonic`, under GUI and capture load, real-time factor 0.7–0.8) is replayed through `MonitorSet` with
evaluations every 0.05 s of wall time. Expected: no STALLED episode except inside the two intervals already identified as
stalls of the *recorder* process (r01 wall 11184.6–11186.1, r02 wall 11399.5–11401.8, `docs/TASK10B_1_MOTION_VIDEO.md`
context); every episode found is listed with its duration. This replays the recorder's view, not the monitor's.

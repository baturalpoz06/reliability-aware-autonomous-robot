# Task 11A pre-registration (written before the replay and the demonstration were run)

Source under test: `safety_supervisor.py` / `safety_supervisor_node.py` (SHADOW MODE), defaults diag_timeout 0.5 s,
unknown_grace 0.25 s, consistency_grace 1.0 s, recovery 2.0 s / 20 reports / 1.0 s simulation time, evaluation every
0.05 s (steady). The supervisor commands nothing. Fingerprint recorded in each output.

## R. Offline replay of recorded diagnostics (`results/task10c/run/t10c_p01.json`, read only)

The 542 recorded `/diagnostics` arrays of the Task 10C pause session (monitor prefix `t10c`, receipt times
`time.monotonic`) are fed to the engine at their recorded wall times, evaluated every 0.05 s of wall time. Anchors from
`results/task10c/analysis/t10c_p01_analysis.json`: A1 = 15568.01873 (last clock change before the pause), first clock
change after the resume 15572.01855. Expected:
- **R1** NORMAL is first reached 2.0–2.6 s after the first array whose statuses are all clean.
- **R2** no non-NORMAL decision between the first NORMAL and A1.
- **R3** STOP_REQUIRED within 0.70 s after A1 (frozen reports are duplicates → DIAGNOSTICS_STALE after 0.5 s, or the
  monitor's CLOCK_STALLED, whichever comes first); STOP_REQUIRED for every decision from then until the resume.
- **R4** after the resume: NORMAL only after ≥ 2.0 s of wall time after the first clock change, and within 4.0 s.
- **R5** no NORMAL decision while any input is not clean, and 0 transitions to NORMAL other than the two recoveries.

## D. One Gazebo shadow demonstration (`t11a_d01`, run once)

`sim_headless` (robot at rest, no Nav2, no GUI) + `sensor_health_demo.launch.py` (live monitor on `/diagnostics`; injectors
and the faulted monitor on `/rar_fault/*`) + two supervisors via `supervisor_shadow.launch.py`: **live** (input
`/diagnostics`, prefix `sensor_health_live`) and **faulted** (input `/rar_fault/diagnostics`, prefix
`sensor_health_faulted`, topics `/rar_fault/{scan,imu,odom}`, output `/rar_fault/supervisor`). Fault schedules
(simulation seconds, faulted streams only): LiDAR drop 25.0–27.0; IMU bias +0.10 rad/s 33.0–37.0; odometry corrupt
43.0–44.0. Then, after simulation time 52, the world is paused for 3.0 s of wall time (`gz service`, from a separate
process) and resumed; 8 s observed after the resume. The recorder logs all four diagnostics topics and `/clock` with
`time.monotonic` receipt times; latencies are wall time from the moment the recorded `/clock` reached the window start.

Expected:
- **D1 live supervisor:** NORMAL from start-up recovery until the pause, with no other decision in between (it must not
  react to the faults on `/rar_fault/*`); STOP_REQUIRED within 0.8 s after the last clock change before the pause; NORMAL
  again 2.0–5.0 s after the first clock change after the resume.
- **D2 faulted supervisor:** LiDAR drop → STOP_REQUIRED with trigger `lidar` within 1.0 s of 25.0; IMU bias → DEGRADED
  with trigger `yaw_rate_consistency` within 1.2 s of 33.0; odometry corrupt → STOP_REQUIRED with trigger `odom` within
  0.4 s of 43.0; after each window NORMAL again within 5.0 s of its end, passing through RECOVERY_PENDING; the pause as
  for D1.
- **D3** the faulted supervisor is never NORMAL between (window start + the D2 latency bound) and the window end.
- **D4** passivity: the two supervisor nodes publish only their own output topics (+ `/rosout`, `/parameter_events`);
  `/cmd_vel` has the same publishers before and after the supervisors start.
- Shutdown outcome reported separately (a Gazebo C7 teardown hang is not a functional failure here).

A missed expectation is reported as missed. No threshold or schedule is changed after seeing data.

# Task 10B.1: fault onset during sustained motion, and a recorded Nav2 goal

Simulation only; the consistency monitor stays **passive**. Evidence: `results/task10b_1/` (pre-registration
`PREREGISTRATION.md` with hash log, `run/`, `analysis/`, `video/`, `RUN_NOTES.md`). Nothing in the robot model, the
actuator watchdog, the Collision Monitor, Nav2 parameters or the command routing was changed; the Task 10B source and
thresholds are unchanged (source hashes re-verified inside both runs).

## 1. Result in one table

| Question | Answer |
|---|---|
| Was a fault onset detected while the robot was turning? | **Yes, experimentally demonstrated in simulation (run `t10b1_r01`)**: both injected faults, each with 3.6 s of observed continuous motion before onset |
| IMU bias +0.10 rad/s (primary) | Observed ω = +0.500 rad/s (odom and Gazebo ground truth, 2 s before onset); CONSISTENT → SUSPECT 0.522 s after onset, residual +0.100 rad/s, robot still turning at 0.500 rad/s; CONSISTENT again 0.491 s after the fault ended, still turning |
| Odometry offset −0.10 rad/s (secondary) | Observed ω = −0.500 rad/s; SUSPECT after 0.526 s (r = +0.100); recovery 0.519 s while turning |
| False warnings | None: 0 SUSPECT in 1565 live-monitor records; 0 faulted-monitor SUSPECT outside the two windows; largest clean |r| 0.0089 rad/s (turning) |
| Did Nav2 reach the goal? | **Not in the session with the faults:** `r01` goal ABORTED. **In a separate Nav2-only retry (`r02`) SUCCEEDED**, 0.098 m and 0.041 rad from the goal by ground truth (12 of 13 gate checks; the real-time-factor check T13 failed at 0.751 under the GUI load) |
| Video | Four H.264 clips (Gazebo and RViz for each run); each decodes completely with OpenCV and shows changing, non-uniform frames (§5); playback in a player was not tested |

The in-motion detection is not a new capability: it shows the same behaviour as the at-rest onsets of Task 10B, now with
the robot demonstrably moving. It does not remove the limitations listed in §6.

## 2. Experiment (run `t10b1_r01`, one launch, pre-registered)

`nav2_headless.launch.py` (start (−2.0, −0.5, 0)), `sensor_health_demo.launch.py` (live monitor on `/diagnostics`,
faulted monitor on `/rar_fault/diagnostics`, injectors only below `/rar_fault/`), Gazebo GUI, RViz. The stimulus is a Twist
on `/cmd_vel_nav` (the existing test-injection convention: it passes the velocity smoother, the Collision Monitor and the
watchdog; routing recorded in the run JSON). Times are simulation seconds; T_m = 43.1 s.

| Event | Window | Observed |
|---|---|---|
| Segment A, ω_cmd = +0.5 rad/s in place | 43.10–53.60 | odom ω = +0.500 rad/s from about 43.5 s |
| IMU bias +0.10 rad/s on `/rar_fault/imu` | 47.1–51.1 | SUSPECT stamp 47.622 (episode 47.622–51.552); first CONSISTENT 51.591 |
| Segment B, ω_cmd = −0.5 rad/s | 57.10–67.60 | odom ω = −0.500 rad/s |
| Odometry offset −0.10 rad/s on `/rar_fault/odom` | 61.1–65.1 | SUSPECT stamp 61.626; first CONSISTENT 65.619 |
| Phase 2: Nav2 goal (−0.55, 0.55, 0), scenario `around` | sent at 70.6 (after both monitors were CONSISTENT for 2 s at rest) | ABORTED at 80.77 |

Criteria M, D, R, F, G, N, V are in the pre-registration; the analysis is `results/task10b_1/tools/analyze.py`
(written before the data was inspected) with output in `analysis/t10b1_r01_analysis.json`.

- **M (observed motion before onset): pass for both.** All 56 odom samples in the 2 s before each onset have |ω| ≥ 0.4 rad/s
  (min 0.49999999999999), and the ground-truth yaw rate is +0.5000 / −0.5000 rad/s; continuous motion before onset 3.61 s
  and 3.57 s.
  The odometry is not independent evidence of motion (it follows the wheel commands); the ground-truth yaw rate is.
- **D (detection while moving): pass.** State before onset CONSISTENT, latency 0.522 / 0.526 s (pre-registered bound 0.8 s;
  it is essentially the 0.5 s persistence plus one odometry interval), reason `RESIDUAL_EXCEEDS_TOLERANCE`.
- **R (recovery while moving): pass.** 0.491 / 0.519 s after the fault end, robot still turning. T_f and T_e are the
  scheduled injector times; the residual first rises at 47.151 (0.086), and the diagnostics stamps are the monitor's own
  clock, so latency and recovery are good to about ±0.05 s and the third decimal is not meaningful.
- **F (false warnings): pass.** No SUSPECT on the clean stream; no SUSPECT on the faulted stream outside the windows.
- **G (gaps): no gap.** Maximum gap `/imu` 0.006 s, `/odom` 0.036 s over the whole run (no gap above 0.2 s).
- **Residual under motion:** the clean residual was ≤ 0.0089 rad/s in both segments and over the whole run, including the
  Nav2 goal phase; no |r| above 0.05 rad/s occurred.

## 3. Observed anomaly: a one-record IMU state flicker (not the fault)

At stamp 44.319 (1.2 s into segment A) the live monitor reported the IMU as UNKNOWN (`INSUFFICIENT_CONSECUTIVE_VALID`) for
one record, and the faulted monitor as STALE (`TIMEOUT`); both returned to HEALTHY at once. Consequence: the consistency
status was UNAVAILABLE from 44.319 to 44.811 (live; 0.5 s of evidence discarded and rebuilt), 2.3 s before the first onset
(CONSISTENT again before onset, so D passed; a flicker within 0.5 s before an onset would have made D fail).
**Cause unknown.** At the wall time of the two records the experiment's recorder had received IMU stamps only up to about
44.256, while the monitor's clock read 44.319, about 0.06 s ahead. That fits a delayed IMU delivery, a `/clock` or
simulator stall, or a scheduling stall of the monitor or of the recorder, about equally well. Criterion G is evaluated on
message stamps and would not show a real-time stall; the recorder's wall-time IMU arrival gaps were not analysed for the
fault windows (checked afterwards: one 0.124 s wall-time IMU arrival gap at sim ≈ 45.2 s, 0.9 s after the flicker, and no other gap above 0.1 s during Phase 1; a link to the flicker is not established). The
`r02` record at stamp 26.151 (IMU and odometry UNKNOWN) comes about 0.5 s after the monitors started and is probably
start-up behaviour, not the same event. The monitors were not changed.

## 4. Nav2 goals

| Run | Faults | Result | Sim time | GT final error | Notes |
|---|---|---|---|---|---|
| `r01` | yes, before the goal | **ABORTED** | 10.2 s | 1.44 m, 1.05 rad (GT path 0.76 m) | no recoveries, no watchdog timeout; Nav2 log: `bt_navigator`: "Timed out while waiting for action server to acknowledge goal request for compute_path_to_pose", then "Failed to get result for follow_path in node halt!", "Goal failed"; 18 "Control loop missed its desired rate" warnings |
| `r02` | none (`--nav-only`) | **SUCCEEDED** | 20.6 s | 0.098 m, 0.041 rad (limit 0.15 m / 0.20 rad) | 0 recoveries, 0 watchdog timeouts, path 2.19 m; **12 of 13 Task 7 gate checks pass, T13 fails** (real-time factor during the goal 0.751, required ≥ 0.8: an instrumentation criterion that the GUI and capture load violated; the arrival, clearance, contact, localisation and command-bound checks pass); 81 "missed its desired rate" warnings |

`r02` was added after `r01` aborted (pre-registration Amendment 1; same scenario and parameters; no further retry was
planned); both results are reported. **Cause of the `r01` abort: unknown.** The Nav2 message names the planner action
server not acknowledging a request in time. Machine load is a candidate (both runs ran with the GUIs and capture at a real-time
factor of about 0.7–0.8, and the Task 8.3 headless runs of this goal ended SUCCEEDED 3 of 3), but `r02` is **not a matched control**: it also had a shorter warm-up (12 s instead of 20 s), no 21 s of in-place
rotation before the goal, a lower simulation uptime at the goal (42.9 s against 70.6 s) and idle injectors, so its success
says nothing definite about the cause. A single abort and a single success do not give a failure rate; Nav2
robustness under the GUI is **not** characterised. The goal was reached after the fault injection had ended; neither goal
was reached during a fault.

## 5. Video

Capture is per window (`results/task10b_1/tools/xcapture.py`): `XGetImage` on the Gazebo and RViz windows through libX11,
H.264 through OpenCV (`avc1`, no ffmpeg binary and no package was installed). The root window cannot be read under WSLg.
Each frame's `time.monotonic` is stored (`*_frames.csv`), the same clock as the harness events and `/clock` series in the
run JSON (`raw.clock_series`), so a frame can be related to simulation time to about one frame (0.1 s) plus the capture
latency, which was not measured. A **status bar** is burned into the frames: simulation time, real-time factor, odometry
and ground-truth yaw rate, whether a fault is active, and the two consistency states. It is text drawn from live data for
convenience; the evidence is the run JSON.

| File | Content | Duration |
|---|---|---|
| `t10b1_r01_gazebo.mp4`, `t10b1_r01_rviz.mp4` | 5 s at rest, segment A (IMU fault), rest, segment B (odometry fault), then the aborted Nav2 goal | 65.0 s |
| `t10b1_r02_gazebo.mp4`, `t10b1_r02_rviz.mp4` | the successful Nav2 goal (robot, plan, goal arrow, Navigation 2 panel) | 56.6 s |
| `*_{p1_imu_fault_active,p1_odom_fault_active,p2_nav2_en_route,final}_{gazebo,rviz}.png` | still frames at those moments (no status bar) | – |

Verification (`analysis/*_analysis.json`): all four files exist, open with OpenCV and decode completely (frames 650 / 650 /
566 / 566, 1280×720 for Gazebo and 1280×710 for RViz, nominal 10 fps), first and last frames are not uniform (std 72.7–76.8),
frames change (mean absolute difference 0.14–1.2 grey levels, small for the nearly static Gazebo scene), every logged grab
succeeded, effective capture 9.9998 fps, playback speed 1.002 × wall time. The real-time factor during capture was
0.71–0.76, so **one video second corresponds to about 0.7–0.76 s of simulation time** (the status bar shows the exact
simulation time). Frame selection and the stills were checked by eye. In `r01` the RViz process was still alive at the harness's leftover check and gone about a minute later (Gazebo stopped cleanly).
Not checked: playback in other players, the codec profile beyond OpenCV's decode,
audio (none), other players.

Limitations: the Gazebo camera is a fixed pose set by `video/gz_gui.config` and the robot is small in the Gazebo frame
(it is clearer in RViz); the Gazebo view shifted by itself near the end of `r02` (not scripted; cause not identified);
the RViz recording includes the unchanged default Nav2 panels; frames never dropped but inter-frame intervals reached 0.44 s
under load.

## 6. Limitations and open items

- **One session of faults.** One IMU onset and one odometry onset, both at a constant 0.5 rad/s in-place rotation. Not
  tested: acceleration or deceleration during onset, translation, curved paths, other fault sizes or kinds in motion,
  repetition (n = 1).
- **Idealised stimulus and ideal sensors:** the simulated gyro has Gaussian noise only, odometry is wheel kinematics, and
  in a constant-rate rotation the model error between them is near zero (residual ≤ 0.0089 rad/s). Real wheel slip,
  gyro bias drift and larger noise need their own calibration.
- **The Task 10B clock-stall limitation is unresolved:** after a clock freeze the consistency status stays CONSISTENT
  on frozen evidence until Task 10A detects the stall (about 2 s). Not addressed here (later reduced to about 0.5 s by
  Task 10C, `docs/CLOCK_ROBUSTNESS.md`).
- **The unexplained 0.09 rad/s mid-arc excursion of Task 10B is still open.** It did not recur in the two sessions here
  (largest |r| 0.0089 and 0.0063 rad/s, including a 20.6 s Nav2 goal with turns), but two clean sessions do not explain it.
- The monitors' per-sensor false UNKNOWN/STALE flickers under load (§3) are observed, not fixed.
- Nav2 goal reliability under the GUI is not characterised (§4); `r01`'s abort is unexplained.
- Not a safety mechanism and not a real-world claim.

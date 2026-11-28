# Task 10B.1 pre-registration (written before the measured session)

Question: does the passive yaw-rate consistency monitor (Task 10B, unchanged source and parameters) detect an injected
fault **while the robot is physically turning**? Plus one real Nav2 goal, recorded on video. Simulation only.

## Development probes before this file (no fault injection, no robot motion, disclosed)

Two probes (domain 224) started `nav2_headless.launch.py`, the Gazebo GUI and RViz, to find out whether a window can be
captured under WSLg (yes: per-window `XGetImage` through ctypes; the root window is refused with BadMatch; OpenCV writes
H.264 with `avc1`; there is no ffmpeg binary and none was installed) and to check the framing. They produced no
evidence for the questions below. The measured session is one launch, run once (`t10b1_r01`); a failed or invalid run
is reported, not silently repeated.

## Fixed a priori

- Source under test: the Task 10B final source (fingerprint `bc129622f83d`, `results/task10b/final_source/`), parameters
  unchanged: tolerance 0.05 rad/s, clear tolerance 0.03 rad/s, persistence 0.5 s on and off, lag 0, frozen-count 40.
  No threshold is changed after seeing results. The robot model, watchdog, Collision Monitor, Nav2 parameters and
  command routing are not modified. The recorded file hashes of the installed source are stored in the run JSON.
- One launch of `nav2_headless.launch.py` (default start pose (−2.0, −0.5, yaw 0), `robot_radius` 0.30 as it is in the
  repository), then `sensor_health_demo.launch.py` (live monitor on `/diagnostics`, faulted monitor on
  `/rar_fault/diagnostics`, injectors writing only below `/rar_fault/`), the Gazebo GUI client and RViz.
- Test stimulus: a Twist on `/cmd_vel_nav` (the velocity-smoother input, existing `inject` convention; it passes the
  smoother, the Collision Monitor and the actuator watchdog), 20 Hz of simulation time, in-place rotation (v = 0).

## Timeline (simulation seconds; T_m = simulation clock when segment A starts, read at run time and baked into the schedules)

| t | Event |
|---|---|
| T_m … T_m + 10.5 | segment A: ω_cmd = +0.5 rad/s (about 5.25 rad), then zero command for 1 s |
| T_m + 4.0 … T_m + 8.0 | `/rar_fault/imu`: bias +0.10 rad/s on angular_velocity.z (**primary experiment**) |
| T_m + 14.0 … T_m + 24.5 | segment B: ω_cmd = −0.5 rad/s, then zero command for 1 s |
| T_m + 18.0 … T_m + 22.0 | `/rar_fault/odom`: bias −0.10 rad/s on twist.angular.z (secondary) |
| after T_m + 25.5 | wait until the robot is at rest and both monitors report CONSISTENT for ≥ 2 s |
| then | Phase 2: Nav2 `NavigateToPose` goal of scenario `around`: (−0.55, 0.55, yaw 0) in `map` (3 of 3 SUCCEEDED in Task 8.3 at the current radius) with the existing ground-truth validation |

## Expected results and criteria (evaluated mechanically from the recorded data)

- **M (observed motion before onset), per onset T_f:** every `/odom` twist.angular.z sample with stamp in
  [T_f − 2.0, T_f] has |ω| ≥ 0.40 rad/s with the commanded sign, **and** the Gazebo ground-truth yaw rate (unwrapped
  Δyaw/Δt over the same interval) has |mean| ≥ 0.40 rad/s. If M fails for an onset, that onset is **not** an in-motion
  test and is reported as such, whatever the detector did.
- **D (detection while moving):** the faulted monitor's consistency status is CONSISTENT at its last record before
  T_f; its first SUSPECT record (reason `RESIDUAL_EXCEEDS_TOLERANCE`) has a stamp in (T_f, T_f + 0.8 s]; at that stamp the
  `/odom` |ω| ≥ 0.40 rad/s; the residual at detection is 0.10 ± 0.02 rad/s. Latency = stamp(first SUSPECT) − T_f.
- **R (recovery while moving):** CONSISTENT again within 0.8 s after the fault end T_e, at a stamp where the robot is
  still turning (|ω_odom| ≥ 0.40 rad/s).
- **F (false warnings):** the live monitor (`/diagnostics`) is never SUSPECT during the whole session, including
  Phase 2; the faulted monitor has no SUSPECT episode outside [T_f, T_e + 1.0 s] of the two windows. UNAVAILABLE
  episodes after warm-up are listed.
- **G (data gaps):** maximum inter-sample gap of `/imu` and `/odom` in each analysis window is reported; a gap of more
  than 0.2 s inside [T_f − 2.0, T_e + 1.0] makes that window **inconclusive**.
- **N (Nav2 goal):** the action result is SUCCEEDED, ground-truth final pose within 0.15 m and 0.20 rad of the goal
  (the Task 7 gate), no watchdog timeout during the goal. Anything else is reported as it happened (ABORTED, timeout, …).
  The goal is sent only after the diagnostics have recovered; it is **not** sent during a fault.
- **V (video):** the files exist, decode with OpenCV, frame count ≥ 80 % of duration × fps, first and last frames are
  not uniform, the mean absolute difference between consecutive frames is above zero, and per-frame wall times are
  stored (`time.monotonic`, the same clock as the harness events and the `/clock` series) so that video and ROS data
  can be related. A burned-in status bar shows values that the harness measured; it is a convenience, not evidence.
- Not changed or claimed: the Task 10B clock-stall limitation (CONSISTENT on frozen evidence for about 2 s) is **not**
  addressed here and stays open; the unexplained 0.09 rad/s mid-arc excursion of Task 10B stays open (this session may
  or may not show a comparable one; any |r| > 0.05 outside the fault windows is reported).
- Shutdown outcome (gz stop, escalations, leftovers) is reported separately; a Gazebo teardown hang (Task 9 C7) is not a
  functional failure of the experiment.

## Amendment 1: Nav2-only demonstration retry `t10b1_r02` (written after r01, before r02 was started)

Run `t10b1_r01` (the session above) ended with Nav2 **ABORTED** for the Phase 2 goal; its fault-test results are not
affected and stay as measured. Because the user asked to see the robot reach a goal, one further session is run
**only to demonstrate the Nav2 goal**: same launch, same scenario `around` goal, same Nav2 parameters, same videos
and criteria N and V, `--nav-only` (empty fault schedules, no Phase 1 motion, monitors still running). Differences
from r01: the status bar uses brighter colours and a second line; the harness waits for the GUI processes to exit.
r01 is **not** replaced: both runs are reported whatever r02 shows, and no further retry is planned. r02 says nothing
about fault detection. The harness version used for r01 is kept as `tools/session_run_r01.py`.

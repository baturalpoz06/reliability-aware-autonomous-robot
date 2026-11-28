# Task 10B pre-registration (written before any Task 10B simulation run)

Source under test: Task 10A final source plus the Task 10B consistency check (fingerprint recorded in each run file).
Simulation only, one run (`results/task10b/tools/integration_run.py`, run ID `t10b_i01`): `sim_headless` (no Nav2) plus
`sensor_health_demo.launch.py` with the schedules below. Robot motion comes from the existing `rar_move` helper (a
test stimulus on `/cmd_vel`; no monitor or injector publishes a command).

## Fixed a priori (not tuned on data)

Consistency check: tolerance 0.05 rad/s, clear tolerance 0.03 rad/s, persistence 0.5 s on and off, lag 0, at least 2
IMU samples per odometry interval, IMU frozen check after 40 bit-identical samples. Basis: gyro noise σ = 2e-4 rad/s
(SDF), interval mean of about 7 samples; kinematic model error ≤ 0.35 % of |ω| (Week 1 wheel-separation result);
acceleration transients last ≤ |ω| / 2 rad/s² = 0.25 s at 0.5 rad/s, shorter than the 0.5 s persistence.

## Timeline (simulation seconds) and isolated faults (faulted topics only)

| t (s) | Event |
|---|---|
| ≈12–18 | `rar_move --angular 0.5 --duration 6` (rotation) |
| 14.0–17.0 | `/rar_fault/imu`: bias +0.10 rad/s on angular_velocity.z |
| ≈20–26 | `rar_move --linear 0.1 --angular 0.3 --duration 6` (arc) |
| 20.5–22.0 | `/rar_fault/odom`: bias −0.10 rad/s on twist.angular.z |
| 23.0–24.5 | `/rar_fault/imu`: stuck (data frozen, stamps fresh) |
| ≥ 28 | world paused for 4.0 s of wall time, then resumed |
| after resume | two injector launch attempts onto live topics (remap and parameter) |

## Expected results

- **E1 CLOCK_STALLED:** after the pause, every sensor on both monitors reports UNKNOWN with reason `CLOCK_STALLED` and
  `clock_stalled=true`; first such record 2.0–2.6 s of wall time after the pause was confirmed; the consistency status
  is UNAVAILABLE meanwhile. After resuming, all sensors HEALTHY within 1.0 s wall, consistency CONSISTENT within 1.5 s wall.
- **E2 Injector refusal:** an injector with `output_topic:=/rar_fault/t10b_x` remapped by `-r /rar_fault/t10b_x:=/scan`,
  and one with `output_topic:=/imu`, both exit non-zero within 15 s with the "must be below /rar_fault/" error; the
  publisher counts on `/scan` and `/imu` are unchanged (1) before and after.
- **E3 Diagnostics separation:** `/diagnostics` carries only `sensor_health_live` statuses and `/rar_fault/diagnostics`
  only `sensor_health_faulted` statuses; one publisher each.
- **E4 No false alarm on clean data:** the live monitor's consistency status never becomes SUSPECT (including rotation
  start and stop); it is CONSISTENT after startup except UNAVAILABLE during the pause.
- **E5 Semantic faults on the faulted monitor:**
  - IMU bias: SUSPECT (`RESIDUAL_EXCEEDS_TOLERANCE`) within 0.8 s of 14.0; CONSISTENT within 0.8 s of 17.0.
  - Odometry bias: same bounds relative to 20.5 and 22.0.
  - IMU stuck: SUSPECT (`IMU_VALUE_FROZEN`) within 0.4 s of 23.0; CONSISTENT within 0.8 s of 24.5.
- **E6 Task 10A semantics preserved:** during the three semantic-fault windows the faulted monitor's per-sensor states
  stay HEALTHY (bias and stuck data are structurally valid and fresh).
- Shutdown outcome reported separately; a Gazebo teardown hang (Task 9 C7) is not a functional failure here.

A missed expectation is reported as missed, not re-run away. No parameter is changed after seeing the data.

## Amendment 1: offline semantic-fault scenarios (written while t10b_i01 was running, before its data was inspected)

Replay of the recorded live `/imu` and `/odom` of `t10b_i01` (header stamps, yaw rates) through the consistency core
with the a priori parameters above, evaluated every 0.05 s on the stamp clock, inputs treated as HEALTHY. Faults are
applied to the recorded values (data level, deterministic; seed 11 for S8). Expected outcomes:

| ID | Fault | Window (sim s) | Expected |
|---|---|---|---|
| S0 | none (clean replay) | – | 0 SUSPECT episodes; residual statistics reported per motion phase |
| S1 | IMU bias +0.02 rad/s (below tolerance) | 13–17 | not detected (documented limit) |
| S2 | IMU bias +0.06 rad/s | 13–17 | SUSPECT within 0.8 s, CONSISTENT within 0.8 s after the end |
| S3 | IMU bias +0.10 rad/s at rest | 6–9 | SUSPECT within 0.8 s (bias is visible without motion) |
| S4 | odometry offset −0.10 rad/s | 21–24 | SUSPECT within 0.8 s, recovery within 0.8 s |
| S5 | IMU stuck at its window-start value while turning | 14–16 | SUSPECT within 0.8 s (frozen check and residual) |
| S6 | IMU stuck at rest | 6–8 | SUSPECT via the frozen check only; with the frozen check disabled: not detected |
| S7 | one IMU sample +5 rad/s at 15.0; one odometry sample +1 rad/s at 22.0 | – | no SUSPECT |
| S8 | 20 single-sample IMU spikes of ±2 rad/s at seeded random times | whole run | no SUSPECT |

False positives are SUSPECT episodes outside [start, end + 1 s] of the scenario's own window.

# Yaw-rate consistency monitoring (Task 10B)

Simulation only, **passive**: one more diagnostic status next to the Task 10A sensor states. It commands nothing and
changes nothing in Nav2, the actuator-side watchdog or the collision monitor. Evidence: `results/task10b/`.

## 1. Task 10A integration check (final 10A source plus 10B, one simulation run `t10b_i01`)

Pre-registered in `results/task10b/PREREGISTRATION.md` (hash log `prereg_hash_log.txt`):

| Expectation | Result |
|---|---|
| E1 clock stall: CLOCK_STALLED 2.0–2.6 s (wall) after the pause was confirmed; recovery ≤ 1.0 s; consistency UNAVAILABLE meanwhile, CONSISTENT ≤ 1.5 s after resuming | **Lower bound missed**: 1.902 s (live), 1.999 s (faulted) after the `gz service` call returned. The clock had already frozen before that (the recorder was blocked and processed the queued rows in one burst), so the anchor was late; from the 2 s threshold the freeze was about 0.1 s earlier (inferred, not measured). **Not met as worded:** consistency stayed CONSISTENT on the frozen evidence until the stall was detected (1.9 s after the anchor, see §6); afterwards UNAVAILABLE until resume, then CONSISTENT 0.55 s after resuming. Recovery ≤ 1.0 s held (the exact sub-0.1 s values are below the recorder's resolution) |
| E2 injector refuses live topics (remap `-r /rar_fault/t10b_x:=/scan`, and `output_topic:=/imu`) | Met: exit code 1 in 1.7 s, "must be below /rar_fault/"; `/scan` and `/imu` keep 1 publisher |
| E3 `/diagnostics` only live, `/rar_fault/diagnostics` only faulted | Met: 0 cross records; 1 publisher each |
| E4 no SUSPECT on clean live data | Met: 0 SUSPECT in 854 records. 61 UNAVAILABLE after startup: 43 during the pause and 18 within 0.5 s after resuming (7 queued rows still reporting the stall, 11 while evidence was rebuilt) |
| E5 semantic faults detected (bounds 0.8 / 0.8 / 0.4 s) | Met: IMU bias +0.10 0.514 s (recovery 0.514 s); odometry offset −0.10 0.515 s (0.515 s); IMU stuck 0.214 s via `IMU_VALUE_FROZEN` (0.565 s). **All three onsets were detected at rest or at motion onset**, not during sustained motion (see §4) |
| E6 Task 10A per-sensor states stay HEALTHY under semantic faults | Met |

Shutdown clean (Gazebo via `/server_control` 0.66 s, no escalation, no leftovers); no C7 event in this one run.

## 2. Sensor provenance and independence

| Signal | Source | Frame, units, stamp |
|---|---|---|
| `/imu` `angular_velocity.z` | Gazebo IMU sensor on `imu_link` (fixed to `base_link`, identity pose): simulated rigid-body rate plus Gaussian noise σ = 2e-4 rad/s, no bias term (model SDF) | `imu_link`, rad/s, 200 Hz, stamps quantized by the 3 ms physics step |
| `/odom` `twist.angular.z` | Gazebo DiffDrive: wheel-joint kinematics with wheel separation 0.288 m and radius 0.033 m; no IMU input | `odom` → `base_footprint`, rad/s, about 27.8 Hz |
| `/joint_states` wheel velocities | same wheel joints as the odometry | rad/s per wheel |

- `imu_link`, `base_link` and `base_footprint` share one orientation, so both z rates describe the same body yaw rate
  and sign (Week 1: IMU ω_z matched ground truth to 2.2e-6 rad/s while turning).
- **Independent enough for a disagreement check:** nothing fuses the IMU into the odometry (no EKF in this stack); one
  is the body's rate, the other the wheels' kinematic estimate. Week 1 showed the odometry follows the wheel model, not
  the body: with the old 0.287 m separation it reported 0.5000 rad/s while the body turned at 0.4983.
- **Not independent of the simulation:** both come from the same physics, so in a healthy simulation they disagree only
  through model error, slip or an injected fault. Neither is ground truth. `/joint_states` is not a third independent
  source; it shares the wheel joints with the odometry.

## 3. Design

Per odometry sample k with header stamps t_{k−1} < t_k:

    r_k = mean{ ω_imu,z(s) : t_{k−1} − L < s ≤ t_k − L }  −  ω_odom,z(t_k)

- The IMU is averaged over the odometry interval (about 7 samples), so both sides describe the same time span; L
  (`lag_s`, default 0) can shift the window if the odometry velocity were delayed. An odometry sample is held until an
  IMU sample at or after the end of its window has arrived (stamp alignment, not arrival order).
- Rejected: intervals longer than 0.2 s, fewer than 2 IMU samples, duplicate odometry stamps. Duplicate IMU stamps are
  not rejected (they would be counted twice in the mean).
- Decision, in odometry-stamp time: accumulate the time with |r| > τ (exceed) or |r| ≤ τ_c (clear); a sample on one side
  resets the other accumulator, and a sample in between (τ_c < |r| ≤ τ) or a rejected interval resets neither
  (hysteresis). SUSPECT after `persist_on_s` of accumulated exceedance, CONSISTENT after `persist_off_s` of accumulated
  clearance. The accumulation is therefore not strictly contiguous: exceedances separated only by in-between samples add
  up, and CONSISTENT is kept as long as |r| ≤ τ. Neither case has a dedicated test.
- Optional frozen check: 40 bit-identical IMU values in a row (0.2 s at 200 Hz) → SUSPECT (`IMU_VALUE_FROZEN`). It relies
  on the simulated gyro noise; a noise-free or coarsely quantized real gyro would trigger it at rest (parameter
  `consistency_imu_frozen_count`, 0 disables).

| State | Level | When |
|---|---|---|
| UNAVAILABLE | STALE | an input is not HEALTHY in Task 10A (`INPUT_IMU_<state>` / `INPUT_ODOM_<state>`; the evidence is discarded), no residual yet, no residual for 0.5 s, too little consistent evidence, or after a reset (clock discontinuity, decreasing stamps) |
| CONSISTENT | OK | accumulated |r| ≤ τ_c for `persist_off_s`, then kept while |r| ≤ τ |
| SUSPECT | WARN | accumulated |r| > τ for `persist_on_s`, or the IMU value is frozen |

A priori parameters (`results/task10b/PREREGISTRATION.md`, not tuned on data): τ = 0.05 rad/s, τ_c = 0.03 rad/s,
persistence 0.5 s on and off, L = 0. Basis: gyro noise, ≤ 0.35 % kinematic model error, and acceleration transients of
≤ |ω| / 2 rad/s² = 0.25 s at 0.5 rad/s.

ROS: the existing `rar_sensor_health` node publishes it as `<prefix>: yaw_rate_consistency` (hardware id `imu+odom`)
with residual, IMU mean, odometry rate, accumulators, counters and the parameters as key/values. It only uses messages
without Task 10A validator (structural) problems; the Task 10A stamp checks (lag, future, zero, backward) do not exclude a
sample from the consistency check (decreasing stamps reset it in the core). It resets on the Task 10A
clock-discontinuity events (this node-level wiring is not tested; the core reset is). The per-sensor statuses are
unchanged. Both monitors use hardware id `imu+odom`; only the status-name prefix tells live from faulted.

**SUSPECT means "the gyro and the wheel kinematics disagree".** It does not say which one is wrong: an IMU bias, an
odometry offset, wheel slip and a wrong wheel geometry look alike.

## 4. Semantic fault results

Online (`t10b_i01`, faults on `/rar_fault/*` only): see E5 above. New injector kinds: `bias` (adds a value to the yaw
rate) and `stuck` (repeats the first in-window message's data with fresh stamps).

**Motion state of the fault windows (correction after review).** `rar_move` start-up shifted the motion: rotation
14.36–20.23 s, arc 23.69 s to about 29.8 s (from `/odom`; the watchdog logged its timeout after the arc at 30.075 s).
Every fault *onset* was therefore detected at rest or at motion onset: online IMU bias at 14.514 s (rotation began at
14.36 s), odometry offset (20.5–22.0) and the stuck IMU (detected at 23.214 s) at rest; offline S2 (13.5 s), S3, S4
(21.5 s), S5 and S6 at rest. **No fault onset was detected during sustained motion.** What the run does show under
motion: SUSPECT was *held* while turning (online IMU bias 14.6–16.95 s: 47 of 47 rows SUSPECT, r = 0.094–0.100 rad/s;
stuck IMU during the arc start: r = −0.195 to −0.3 rad/s), and the clean residual stayed below τ during motion except
for the unexplained excursion below. Detecting an onset during motion is supported only by the synthetic unit tests
(e.g. the stuck-while-turning test); a motion-time onset run would need a new run ID.

Offline (`results/task10b/offline/`, the recorded live `/imu` and `/odom` of `t10b_i01`, data-level faults,
pre-registered as Amendment 1, evaluated every 0.05 s):

| ID | Fault | Detected | Latency | Recovery | False-positive episodes |
|---|---|---|---|---|---|
| S0 | none | – | – | – | 0 |
| S1 | IMU bias +0.02 rad/s (below τ) | no (expected) | – | – | 0 |
| S2 | IMU bias +0.06 rad/s (onset at rest) | yes | 0.50 s | 0.50 s | 0 |
| S3 | IMU bias +0.10 rad/s at rest | yes | 0.55 s | 0.55 s | 0 |
| S4 | odometry offset −0.10 rad/s | yes | 0.50 s | 0.50 s | 0 |
| S5 | IMU stuck, planned "while turning"; detected at 14.2 s, before the rotation began (14.36 s) | yes (frozen) | 0.20 s | 0.55 s | 0 |
| S6 | IMU stuck at rest | yes (frozen) | 0.20 s | 0.05 s | 0 |
| S6b | IMU stuck at rest, frozen check off | no (expected) | – | – | 0 |
| S7 | one IMU sample +5 rad/s, one odometry sample +1 rad/s | – | – | – | 0 |
| S8 | 20 seeded single IMU spikes ±2 rad/s | – | – | – | 0 |

All pre-registered offline outcomes were met. Clean-replay residuals: at rest p99 |r| 2.2e-4 rad/s, max 0.002; while
turning p99 0.0088, max 0.0091 (no sample above τ). **The offline maximum is biased low:** the recorder missed sim
27.97–30.24 s (it was blocked mainly waiting for the `rar_move` processes, then by the pause service call). In that gap
the online monitors saw an excursion **in the middle of the arc**, not at a stop: r = −0.0137, −0.0905, −0.0720,
−0.0367 rad/s at stamps 28.47–28.62 s (identical on the live and the faulted monitor, so it is in the simulated data),
no SUSPECT. **Cause unknown:** raw IMU and odometry for that interval were not recorded; a command timeout is excluded
(the watchdog logged none between 20.445 s and 30.075 s); all recorded speed changes (rotation start and stop, arc
start) gave |r| ≤ 0.009 rad/s. It is the only residual above τ in the run, and only the 0.5 s persistence kept it from
becoming SUSPECT. Detection latency is essentially `persist_on_s` (0.5 s) plus up to one odometry interval and one
evaluation period.

## 5. Tests

63 sensor tests pass (`test_sensor_consistency.py` 19, `test_sensor_health.py` 23, `test_sensor_faults.py` 15,
`test_sensor_health_node.py` 6), covering agreement, persistent disagreement with latency bounds, below-tolerance bias,
odometry offset, noise and spikes, a disagreement just shorter than the persistence, hysteresis, timestamp alignment, lag
compensation, unhealthy inputs and evidence reset, insufficient evidence, clock discontinuity, frozen and stuck values,
duplicate stamps, and in the node: CONSISTENT on agreeing data, UNAVAILABLE with an INVALID input and during a clock
stall. The clock-discontinuity tests are core-level (stamp decrease, explicit reset); the node's reset on Task 10A clock
events is not tested. The static passivity guard in `test_sensor_health_node.py` does not list `sensor_consistency.py`
(it publishes nothing; checked by inspection). Unit-only suite (`RAR_SKIP_SIM=1`) on the final source: 256 tests, 0 failures, 27 skipped (all simulation tests)
(`results/task10b/final_source/`, fingerprint `bc129622f83d`; the integration run used `27367f4281e3`, the difference is
three lint-only edits).

## 6. Limitations

- **Minimum detectable disagreement is about 0.05 rad/s (2.9 °/s), sustained for 0.5 s.** Smaller biases (S1), slow
  drifts and slip below that level are not detected. The thresholds come from the simulation's noise model and one run;
  a real IMU (larger noise, temperature drift) and real wheel slip need their own calibration.
- **No attribution:** the residual cannot say which sensor is faulty; a third independent source would be needed.
- **A stuck gyro at rest is only caught by the frozen check**, which depends on simulated noise. A stuck value equal to
  the true rate while moving at constant rate is not caught by the residual.
- **CONSISTENT on frozen evidence during a clock stall.** Residual age is measured on the simulation clock, so when the
  clock freezes the last residual never ages; the status stays CONSISTENT until Task 10A detects the stall (2 s of wall
  time) and its inputs become UNKNOWN. In `t10b_i01` this lasted 1.9 s after the anchor. This matches the Task 10A
  per-sensor states, which also stay HEALTHY for those 2 s. Proposed, not implemented: a wall-clock age bound, which
  would need care at real-time factors below 1. **Task 10C (`docs/CLOCK_ROBUSTNESS.md`) reduced this window:** the
  stall bound is now 0.5 s of wall time, consistency turns UNAVAILABLE (`CLOCK_STALLED`) on the stall and discards its
  evidence; in session `t10c_p01` CONSISTENT on frozen evidence lasted at most 0.47 s after the last clock change.
- **No onset detection during sustained motion** was demonstrated in Task 10B itself (§4); online and offline onsets were
  at rest or at motion onset. Task 10B.1 (`docs/TASK10B_1_MOTION_VIDEO.md`) later demonstrated an IMU-bias and an
  odometry-offset onset during a constant 0.5 rad/s in-place rotation (n = 1 each); acceleration, translation and curved
  paths are still untested.
- **Odometry lag not characterized:** L = 0. Recorded speed changes gave |r| ≤ 0.009 rad/s, but one unexplained mid-arc
  excursion reached 0.09 rad/s for about 0.1 s (§4), with little margin to the 0.5 s persistence. Faster manoeuvres,
  higher accelerations or a longer excursion of the same unknown kind could produce a false SUSPECT.
- **One run:** E1–E6 and the online latencies come from one simulation run; offline scenarios reuse that run's data,
  which has recording gaps (`results/task10b/RUN_NOTES.md`).
- **Evaluation is sampled** every 0.05 s (wall), as in Task 10A.
- Not a safety mechanism. A future supervisor may treat SUSPECT as "do not trust the odometry/IMU heading" and must treat
  UNAVAILABLE as "unknown", acting only through the existing safety architecture (collision monitor, actuator watchdog,
  single `/cmd_vel` owner).

# Wheel-Separation Correction (Week 1 / Task 5)

Status: **experimentally demonstrated** in simulation (4 + 4 launches, 2026-10-13); adopted in the project-local default model.
Pre-registration: `results/task5/PREREGISTRATION.md` (SHA-256 `4e22452c…3b31`, recorded in every run JSON; it was not amended).
Raw data: `results/task5/ab_20261013T100526_{A,B}_0{1..4}.json`, aggregate `…_report.json`, launch logs `results/task5/raw/`.

## 1. Geometry (Stage 1)

| Quantity | Value | Source |
|---|---|---|
| Wheel joint / collision / inertial y offsets | +0.144 m (left), −0.144 m (right) in the model frame; link pose is identity | `models/*.sdf.xacro` (`wheel_left_link`, `wheel_right_link`, joints) and `/opt/ros/jazzy/.../gz_waffle.sdf.xacro` (same values); URDF `turtlebot3_waffle.urdf` has the same joint origins |
| Distance between wheel centres | **0.288 m** | 2 × 0.144 |
| Wheel collision | cylinder r = 0.033 m, length 0.018 m (contact patch centre = wheel centre ± 0.009 m) | SDF |
| DiffDrive `wheel_separation` upstream and in the Task 3/4 override | **0.287 m** | SDF line 464 (upstream) / 490 (override) |
| Wheel radius (plugin = geometry) | 0.033 m | SDF |

So 0.288 m is the wheel-centre separation of Gazebo's physics model, and the plugin is configured 1 mm short. The
upstream value 0.287 m is not documented in the SDF; whether it was an intentional effective track width (e.g. for
the wheel-width contact patch) is **unknown**. The measurement below shows that the effective track of the
simulated robot is 0.288 m, so no intentional compensation is present.

Analytical prediction. DiffDrive converts (v, ω) to wheel speeds v_{r,l} = v ± ω·s_p/2 and integrates its odometry
with the same s_p. With true separation s_t: ω_true = ω·s_p/s_t, v_true = v (independent of s). Configuration A:
ρ = ω_true/ω = 0.287/0.288 = 0.996528 (−0.347 %, i.e. 3.5 mrad per rad turned; 0.0139 rad over the 8 s, ≈ 4 rad turn).
Configuration B: ρ = 1. Translation, and therefore the left/right arc origin-speed asymmetry, are predicted
**not** to depend on s.

## 2. Experiment (Stage 2)

A = `turtlebot3_waffle_imu_fixed.sdf.xacro` (0.287), B = `turtlebot3_waffle_imu_sep288.sdf.xacro` (0.288). `diff A B` is one
line plus one comment (test: `test_candidate_differs_from_imu_reference_only_by_wheel_separation`). Same world,
URDF, bridge, sensors, spawn pose (0.55, 0.55, yaw 0), commands and analysis code; launches interleaved
A,B,A,B,A,B,A,B, one fresh simulation each, unique ROS domain. Per launch: 4 s stationary; straight 0.1 m/s 2 s;
arc ±0.2 rad/s at 0.1 m/s 2 s each; rotate +0.5 rad/s 8 s; rotate −0.5 rad/s 8 s; each followed by one zero command
and 1.5 s of observation. Ground truth: Gazebo `dynamic_pose/info`. Tools: `rar_wheelsep_ab` (`wheel_separation_ab.py`,
9 unit tests on the pure logic). Wall time of the 8 launches: 6.0 min.

Reproducibility. Simulation is deterministic here: the four launches of each configuration agree to ≲ 1e-7 in every
rate (cumulative angles vary by up to ~0.01 rad because commands are timed on `/clock` with a 20 Hz publisher), so the 4 repetitions demonstrate determinism, not variance. Gazebo sensor-noise seeds are **not configured**
and not recorded (the SDF has no seed; Gazebo's default generator is used), so IMU noise differs between runs
(visible as ~1e-5 rad/s scatter in the IMU means). Model SHA-256, load average, package versions and the
pre-registration hash are stored per run.

## 3. Results (Stage 2/3)

Means of 4 runs per configuration (spread over runs in parentheses where non-zero beyond 1e-7).

| Quantity | A (0.287) | B (0.288) | Prediction |
|---|---|---|---|
| ρ = GT ω / command, rotate +0.5 | 0.9965278 | 1.0000000 | A 0.9965278, B 1 |
| ρ, rotate −0.5 | 0.9965278 | 1.0000000 | same |
| GT ω in place, ± | ±0.498264 | ±0.500000 | |
| IMU ω (mean, ±0.5 rotation) | ±0.498256 | ±0.499992 | = GT within noise |
| Odom vs GT cumulative yaw gap, 8 s rotation | 0.01391 rad (0.80°) | < 1e-8 rad | A 0.0139 |
| Arc ±0.2 rad/s: GT ω | ±0.199306 | ±0.200000 | |
| Straight GT speed (0.10 cmd) | 0.100000 | 0.100000 | unchanged |
| Arc left / right GT origin speed (0.10 cmd) | 0.098222 / 0.101800 | 0.098216 / 0.101806 | unchanged |
| GT origin displacement, rotate + / − | 0.00986 / 0.02290 m | 0.00979 / 0.02286 m | unchanged |
| Settle time, rotation / arcs | 0.33 s / 0.16 s | 0.33 s / 0.16 s | |
| Stationary a_x (resting pitch proxy) | 0.0554 m/s² | 0.0555 m/s² | unchanged |
| Specific-force norm | 9.7999–9.8007 | 9.7998–9.8007 | 9.8 |

Pre-registered checks (all evaluated by `wheel_separation_ab.evaluate`, report JSON): R1, P1–P4, G1a–G7 plus the
repetition count, 14 checks: **14 / 14 pass**; max |ρ_B − 1| = 1.8e-10 against the 5e-4 tolerance; max odometry-vs-GT yaw gap in B
5.6e-9 rad against 0.005 rad. The tolerances were far looser than the observed determinism, so the verdict is not
borderline; none was tuned after the measurements.

What the data say beyond the decision:
- The 0.35 % yaw-rate bias in A is **fully** attributable to the 1 mm separation mismatch (residual in B ≈ 1e-10).
- The translational asymmetry (arc left 0.0982, right 0.1018 m/s) and the in-place origin motion are **unchanged**
  (|Δ| < 1e-5 m/s, < 1e-4 m), so they have another cause. The origin speed difference scales with ω·(≈ 9 mm); a lateral
  offset of the rotation centre from the model origin would produce this, but the earlier fixed-offset explanation
  already failed against the in-place displacement (Task 4). **Cause unknown; not investigated further.**
  The in-place displacement also differs between rotation signs (0.0099 m for + versus 0.0229 m for −, in both A and B), which
  is likewise unexplained (the − phase starts from a pose and wobble left by the + phase, so the two are not independent trials).
- Odometry reports exactly the commanded rates in both configurations (it integrates the commanded wheel speeds), so
  it remains **not** independent ground truth. In B its yaw rate happens to agree with GT because the plugin geometry
  now matches the physical geometry, not because odometry observes anything.

## 4. Decision (Stage 3)

All pre-registered criteria hold, so B is adopted:
- `launch/sim_headless.launch.py` default `robot_sdf` → `models/turtlebot3_waffle_imu_sep288.sdf.xacro`.
- `turtlebot3_waffle_imu_fixed.sdf.xacro` (0.287, IMU fix only) is kept unchanged as the reference model and as the
  A arm of the experiment; the pre-Task-5 evidence in `results/task3` and `results/task4` was collected with it.
- Approved differences from the upstream model (checked by `test_model_override.py`): (1) fixed `imu_joint` and a
  0.001 kg inertial on `imu_link`; (2) `wheel_separation` 0.288. IMU and LiDAR heights, odometry covariance and all other
  model parameters are untouched. `/opt/ros` was not modified.
- `criteria.WHEEL_SEP_PLUGIN` = 0.288, so the existing `*_gt_yawrate` gates now expect GT ω = command.
  Those gates are 0.01 rad/s wide and cannot see a 0.0017 rad/s regression; the tight check lives in
  `test_wheel_separation_regression.py` (|ρ − 1| ≤ 5e-4 for both rotation signs).

Order: in every pair A ran before B (minor order confound; load average at start 0.5–3.4 with no pattern).
The real TurtleBot3 specification is believed to use 0.287 m as well (reviewer recollection, **not verified here**), so 0.288 is a
simulation-model choice: it matches this SDF's physics, not necessarily the real robot.

Limitations of the evidence: one world, one spawn pose, short manoeuvres at ≤ 0.5 rad/s and 0.1 m/s on flat ground,
idle machine, software rendering, no sensor-noise seeding. The correction is a kinematic identity and should hold
more widely, but only these conditions were run. The correction makes the *simulated plant* agree with the odometry
model; it does not change what a real robot's odometry would do.

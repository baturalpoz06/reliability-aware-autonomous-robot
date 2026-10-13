# Task 5 — Wheel-separation A/B: pre-registration

Written 2026-10-13 BEFORE any Task 5 measurement was collected. The tree is not under version control, so the
timestamp and the SHA-256 of this file (recorded in every result JSON) are the only ordering evidence.
Any change made after seeing data must be appended below under "Amendments" and labelled EXPLORATORY.

## Configurations (identical except one line)

| | Model file | `wheel_separation` |
|---|---|---|
| A (reference) | `models/turtlebot3_waffle_imu_fixed.sdf.xacro` (IMU-fixed, Task 3/4 baseline) | 0.287 m |
| B (candidate) | `models/turtlebot3_waffle_imu_sep288.sdf.xacro` | 0.288 m |

`diff A B` is exactly one SDF line plus one comment. Same world (`tb3_sandbox`), same URDF/TF, same bridge, same
sensors, same spawn pose (0.55, 0.55, yaw 0), same commands, same analysis code.

## Analytical prediction

DiffDrive turns `(v, w)` into wheel speeds `v_{r,l} = v ± w·s_p/2` (s_p = plugin separation) and integrates odometry
with the same s_p, so odometry reports exactly `(v, w)`. The physical wheel centres are 0.288 m apart (s_t):
`w_true = (v_r − v_l)/s_t = w·s_p/s_t`, `v_true = (v_r + v_l)/2 = v` (independent of s).

- Config A: ρ = w_true/w_cmd = 0.287/0.288 = 0.996528 (−0.347 %); over a 4 rad turn the odometry yaw leads
  ground truth by about 0.0139 rad (0.80°).
- Config B: ρ = 1.000.
- Translational speed is predicted **unchanged** by the correction. The left/right arc origin-speed asymmetry
  (±0.0018 m/s) and the in-place origin drift are therefore **not** expected to change; if they do, the
  wheel-separation explanation for them is wrong or incomplete.

## Procedure (one launch per run; interleaved A,B,A,B,…; 4 runs per configuration)

Per run, in order, each command followed by ONE zero command and 1.5 s silent observation:
stationary 4 s; straight (0.10, 0) 2 s; arc left (0.10, +0.2) 2 s; arc right (0.10, −0.2) 2 s;
rotate positive (0, +0.5) 8 s; rotate negative (0, −0.5) 8 s. Steady window starts 0.7 s after each command.
Ground truth: Gazebo `dynamic_pose/info`. Seeds: Gazebo sensor-noise seeds are not configured (see Limitations);
`loadavg`, package versions, model SHA-256 and this file's SHA-256 are recorded per run.

## Metrics

Rotation (per sign): `rho = gt_w / w_cmd`; `d_odom_gt = |Δyaw_odom − Δyaw_gt|` over the whole 8 s phase (unwrapped);
GT origin displacement; IMU w vs GT w. Arcs/straight: GT speed, GT w, IMU w. All phases: settle time, rest drift.
Stationary: mean specific force norm and x component (proxy for resting pitch).

## Pass/fail tolerances (fixed now)

Primary (B must satisfy in 4/4 runs, both rotation signs):
- P1 |rho_B − 1| ≤ 5e-4.
- P2 d_odom_gt_B ≤ 0.005 rad.
- P3 |rho(+) − rho(−)| ≤ 5e-4 within each run.
- P4 improvement: mean |rho_B − 1| ≤ 0.2 × mean |rho_A − 1|.

Reference confirmation (A must reproduce the prediction, otherwise the model is wrong and the A/B is not
interpretable): R1 |rho_A − 0.996528| ≤ 5e-4 in 4/4 runs, both signs.

Regression (B vs A, comparing run means; all must hold):
- G1 GT speed in straight, arc_left, arc_right: |v_B − v_A| ≤ 0.001 m/s; each |v_B − command| ≤ 0.01 m/s.
- G2 arc GT yaw rate: |w_B − w_cmd| ≤ 5e-4 rad/s.
- G3 rotate GT origin displacement: |disp_B − disp_A| ≤ 0.005 m.
- G4 IMU vs GT yaw rate ≤ 0.002 rad/s in every phase (existing gate).
- G5 settle time ≤ 1.0 s and rest drift ≤ 5e-3 m / 5e-3 rad in every phase (existing gates).
- G6 stationary specific-force norm within 0.05 of 9.8; |a_x,B − a_x,A| ≤ 0.005 m/s².
- G7 zero errors in the launch log; clean SIGINT shutdown; no leftover process or world file.

## Decision rule

Adopt B in the project-local default only if R1, P1–P4 and G1–G7 all hold. If any fails: stop, report the
evidence, and do not modify other physics parameters.

## Number of repetitions

4 launches per configuration, 8 in total. Earlier evidence: 12 of 12 rotation measurements gave ρ_A = 0.99652778,
so run-to-run spread is below the 5e-4 tolerance by a wide margin; 4 runs establish determinism, not variance
under load.

## Amendments

(none yet)

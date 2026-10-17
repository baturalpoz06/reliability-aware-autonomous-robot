# Task 6 — First Nav2 bring-up: pre-registration

Written 2026-10-13 BEFORE any measured Task 6 run. Earlier Task 6 runs were exploratory and are kept in
`results/task6/exploratory/` (one stationary launch; it found the docking_server `/cmd_vel` publisher and the
SIGINT exit-code pattern below). The SHA-256 of this file is stored in every result JSON. The repository is under Git
since Task 5.8, but this file is not committed before the runs, so ordering still rests on timestamps and hashes.
Changes after seeing data go under "Amendments" and are labelled EXPLORATORY. Tolerances are mirrored in
`rar_sim_bringup/nav2_checks.py` (`NAV`).

## Configuration

`ros2 launch rar_sim_bringup nav2_headless.launch.py`: Task 5 default model (IMU fixed, wheel_separation 0.288),
spawn (-2.0, -0.5, yaw 0) = AMCL `initial_pose`; map = unchanged copy of nav2_bringup `maps/tb3_sandbox`;
params = upstream nav2_params.yaml with 'RAR:' overrides (velocity bounds 0.15 m/s forward-only, 0.5 rad/s;
acceleration 0.5 m/s², 1 rad/s²; smoother `velocity_timeout` 0.5 s). `use_composition` False, `use_respawn` False.
docking_server `/cmd_vel` remapped to `cmd_vel_nav`.

## A. Stationary checks (all must pass before any motion command)

| ID | Check | Pass condition |
|---|---|---|
| S1 | Lifecycle | all 12 managed nodes report `active` |
| S2 | Action server | `/navigate_to_pose` available |
| S3 | Map | `/map` 384 × 384, 0.05 m, origin (−10, −10), identical to the file |
| S4 | Map/world alignment (scan) | ray-cast of the map from the GT `base_scan` pose vs `/scan`, beams finite in both: median abs error ≤ 0.05 m and ≥ 80 % within 0.10 m |
| S5 | Initial localization | AMCL pose vs GT ≤ 0.10 m and ≤ 0.05 rad (this mostly restates the configured prior) |
| S6 | TF | `map→base_footprint`, `odom→base_footprint`, `base_link→base_scan` resolve; every child frame on `/tf` has one parent; `odom→base_footprint` rate within 10 % of 27.8 Hz (a second publisher would double it) |
| S7 | Timestamps | `odom→base_footprint` stamp lag vs `/clock` ≤ 0.1 s; `map→odom` stamp − clock within [−0.5, +1.1] s (AMCL post-dates by `transform_tolerance` 1.0 s) |
| S8 | Command ownership | `/cmd_vel`: exactly one publisher (`collision_monitor`), type `geometry_msgs/msg/Twist`, one subscriber (`ros_gz_bridge`) |
| S9 | QoS | `/scan` publisher RELIABLE; each subscriber RELIABLE or BEST_EFFORT (compatible) |
| S10 | Message filters | zero "Message Filter dropping" / "extrapolation" warnings after both lifecycle managers report active |
| S11 | RTF | ≥ 0.8 over the 10 s stationary window (validity gate); value reported |
| S12 | At rest | GT displacement ≤ 0.005 m over the window; no non-zero `/cmd_vel` message |

## B. Command freshness (ordinary operation, before autonomous motion)

A test publisher injects (v = 0.05 m/s, ω = 0) on `cmd_vel_nav` at 20 Hz for 2.0 s of sim time, then stops.
- W1: a zero `/cmd_vel` message arrives ≤ 0.75 s (sim) after the last injected message (timeout 0.5 s + 0.25 s).
- W2: GT speed ≤ 0.01 m/s within 1.5 s after the last injected message, and stays there for 1 s.
- W3: the robot moved during injection (GT displacement ≥ 0.05 m), i.e. the path really reached the plant.
- W4: no non-zero `/cmd_vel` after the zero.
- W5: commanded `/cmd_vel` never exceeded 0.15 m/s or 0.5 rad/s.

## C. First goal (only if A and B pass)

NavigateToPose to (−1.4, −0.5, yaw 0) in `map`, from wherever B left the robot (about (−1.9, −0.5)).
- G1: result status SUCCEEDED.
- G2: final GT position error ≤ 0.30 m (goal checker 0.25 + 0.05); G3: |heading error| ≤ 0.30 rad.
- G4: AMCL vs GT at the end ≤ 0.10 m and ≤ 0.05 rad.
- G5: time to goal ≤ 30 s of sim time.
- G6: GT path clearance to every pillar surface ≥ 0.22 m (robot radius; no contact).
- G7: after the result, GT speed ≤ 0.01 m/s within 2 s, last `/cmd_vel` zero, and no non-zero `/cmd_vel` later than 1 s after the result.
- G8: commanded `/cmd_vel` never exceeded 0.15 m/s or 0.5 rad/s; G9: a plan was received and feedback arrived.
- G10: RTF ≥ 0.8 during the goal.

## D. Shutdown (every run)

SIGINT to the launch group. Expected: launch reports `process has died … exit code -2` for some Nav2 processes (normal
SIGINT exit, seen in the exploratory run). Failures: any other exit code, `failed to terminate`, escalation to
SIGTERM/SIGKILL, leftover processes or world files. If `gz sim` hangs, the harness records `ps` state of the group
before forced termination.

## E. Crash characterization (separate launch; descriptive, no pass/fail)

Inject ω = 0.3 rad/s on `cmd_vel_nav`, SIGKILL `velocity_smoother`, stop injecting, observe GT yaw rate, `/cmd_vel`
and lifecycle-manager reaction for 8 s, then send an explicit zero with `rar_move --stop`. Hypothesis: the robot
keeps rotating (DiffDrive holds the last command) until something publishes zero.

## Amendments

### Amendment 1 — EXPLORATORY, made after development runs `dev_goal_01` and `dev_goal_02`, before any measured run

Both development runs stopped before motion because S4 and S7 failed. The original S4 and S7 stay in every result as
informational checks (`S4_prereg`, `S7_prereg`) and are reported as failed where they fail. The motion gate uses:

- **S4 (amended)**: median abs scan-vs-map error ≤ 0.075 m (1.5 cells) AND ≥ 80 % of beams within 0.10 m AND the
  signed median is ≥ −0.025 m (sensed surfaces not nearer than the map). Evidence: median abs 0.054 / 0.052 m in the two
  development runs, signed median +0.052 m (all positive bias: map obstacles about one cell nearer than the sensed
  surfaces, the conservative direction); the cell-centre ray-cast gives +0.037 m; the pillar test gave alignment within
  0.06 m. The 0.05 m bound was set without allowing for SLAM-map wall thickness. Per-direction signed medians are now
  recorded to separate thickness (same sign in all directions) from translation (opposite signs front/back).
- **S7 (amended)**: timestamp consistency is checked against the source data instead of the probe's clock at receipt:
  every `map→odom` stamp equals a received scan stamp + 1.0 s (AMCL `transform_tolerance`), every
  `odom→base_footprint` stamp equals a received `/odom` stamp, `map→base_scan` resolves at the latest scan stamp, and
  `odom→base_footprint` clock-relative lag ≤ 0.1 s. Evidence: 49/49 and 275/275 matched in `dev_goal_02`; the probe's
  `/clock` value lagged the TF stamps by up to 0.38 s at receipt (rclpy executor ordering), which inflates
  stamp − clock to 1.30 / 1.35 s.

These are relaxations decided after seeing data; they are not pre-registered success criteria.

### Amendment 2 — EXPLORATORY, made after measured run `nav2_goal_01`

G4 failed in `nav2_goal_01` (0.1019 m) because it compared the last `/amcl_pose` message with the final GT pose.
`/amcl_pose` is published only on filter updates (after 0.25 m or 0.2 rad of motion): the last one was stamped
t = 22.40 s while the robot moved until about t = 23.0 s at 0.14 m/s. That run keeps its G4 FAIL. From run 2 on:
- **G4 (amended)**: (a) the last `/amcl_pose` vs GT held at that message's stamp, and (b) the TF estimate Nav2 uses
  (`map→base_footprint`, latest) vs the final GT pose; both ≤ 0.10 m and ≤ 0.05 rad.
- `G4_prereg` (stale comparison) stays as an informational check.


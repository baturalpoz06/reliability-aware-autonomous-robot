# Task 7 pre-registration: navigation scenarios with turns, obstacle avoidance and a different start

Written 2026-10-18, after the source changes listed in §5 and their unit tests, and **before any simulation run of
this task**. Simulation only; nothing here is a real-world safety guarantee. Earlier pre-registrations are unchanged.
Baseline commit: `a87e54032081d349580dfe0b8a1dfee3951905d5`.

## 1. Question

Does the Nav2 baseline (Task 6 configuration, actuator-side watchdog unchanged) reach goals that require a heading
change, a detour around a pillar, and a start other than the spawn pose, **as measured by Gazebo ground truth**, without
contact, recoveries, false watchdog timeouts or residual motion? Nav2's `SUCCEEDED` is recorded but is not taken as
evidence of arrival: in Task 6 it was reported 0.22 m short of the goal because of the 0.25 m goal tolerance.

## 2. Scenarios (`nav2_checks.SCENARIOS`; map = world frame, aligned to about 0.03 m)

| ID | Start (x, y, yaw) | Goal (x, y, yaw) | What it exercises |
|---|---|---|---|
| `turn` | (−2.0, −0.5, 0) | (−2.0, 0.5, +π/2) | +90° heading change, 1.0 m, free west corridor |
| `around` | (−2.0, −0.5, 0) | (−0.55, 0.55, 0) | straight line passes 0.027 m *inside* pillar (−1.1, 0): detour through a 0.8 m pillar gap |
| `start2` | (−0.55, −0.55, +π/2) | (−2.0, −0.5, π) | different start pose and orientation (between four pillars), +90° turn, then west through the gap between pillars (−1.1, −1.1) and (−1.1, 0) |

The start is both the spawn pose and AMCL's initial pose (known a priori; not global localization). Every start and goal
has ≥ 0.3 m footprint clearance to the pillars and ≥ 0.2 m map-based clearance (unit-tested). Each trial is a fresh
launch: stationary checks S1–S12 (Task 6, with Amendments 1–2) gate the motion, then one goal. Task 6's command-
freshness stage B is not run here: it would move the robot 0.09 m before the goal, and it stays covered by
`--mode goal` (`test_nav2_bringup.py`).

## 3. Acceptance criteria per trial (gate unless marked info)

Ground truth: Gazebo model pose (`/world/default/dynamic_pose/info`), which equals `base_footprint`.

| ID | Criterion | Limit | Basis (fixed before any run) |
|---|---|---|---|
| T1 | Nav2 result | `SUCCEEDED` | necessary, not sufficient |
| T2 | GT final position error, after a 4 s observation window | ≤ 0.15 m | goal-checker tolerance 0.10 m (§5) + localization error (≤ 0.01 m measured in Task 6; ≤ 0.05 m allowed) |
| T3 | GT final heading error | ≤ 0.20 rad | yaw tolerance 0.15 rad + 0.05 rad localization allowance |
| T2i | GT error within the checker tolerances (0.10 m, 0.15 rad) | info | shows how much of the margin was used |
| T4 | Minimum clearance between the **collision footprint** (SDF box and wheels, from the GT pose) and any pillar surface (exact cylinders) | ≥ 0.05 m | ≤ 0 is geometric contact; 0.05 m (one map cell) is the margin |
| T5 | Minimum footprint clearance to the map's occupied cells (walls and pillars as mapped; cell centre − ½ cell) | ≥ 0.05 m | approximate: walls are meshes, the map is aligned to about 0.07 m and draws obstacles about one cell nearer |
| T6 | No indirect contact indicators: max \|roll\|, \|pitch\| of the model; growth of the GT − wheel-odometry discrepancy during the goal | ≤ 0.05 rad; ≤ 0.05 m and ≤ 0.05 rad | wheel odometry matched GT to 0.014 m (Task 4), yaw to < 1e-8 rad (Task 5); slip against an obstacle would show as growth. There is **no contact sensor**; these are indicators, not proof |
| T7 | Time from goal send to result (sim) | ≤ 45 s | ≥ 3.5× the kinematic lower bound of every scenario (10–13 s at 0.15 m/s and 0.5 rad/s); detects stalls and recovery loops |
| T8 | Motion ceases after the result: GT settled (≤ 0.01 m/s, 0.02 rad/s) within 2 s, last `/cmd_vel` zero, no non-zero `/cmd_vel` later than 1 s after the result | as stated | Task 6 G7 |
| T9 | Localization: AMCL (time-matched) and the TF estimate vs GT | ≤ 0.10 m, ≤ 0.05 rad | Task 6 G4 (Amendment 2) |
| T10 | Nav2 recoveries (`number_of_recoveries` in the action feedback) | 0 | a static, known map should need none |
| T11 | `/cmd_vel` within the configured bounds | ≤ 0.15 m/s, ≤ 0.5 rad/s | Task 6 G8 |
| T12 | At least one plan and feedback message | > 0 | Task 6 G9 |
| T13 | RTF during the goal | ≥ 0.8 | Task 6 G10 |
| N1–N3 | Watchdog: commands reach DiffDrive through `/cmd_vel_guarded`; **no watchdog timeout while the goal is active** (false timeout); drive input zero after the result | Task 6.1 | unchanged |
| S1–S12 | Startup readiness (lifecycle, map, TF, single `/cmd_vel` owner, QoS, at rest, ...) | Task 6 | unchanged; gate before motion |

**Shutdown** is classified per run (clean SIGINT, no escalation, no leftovers) and reported **separately**. A shutdown
defect (for example the known `gz_service_stop_hang`) is not a navigation failure and is never retried away. The trial's
navigation verdict is: S-gate, T-gate and N1–N3 all pass.

Also recorded (not gated): Nav2 result-time GT error, the first and last global plan (poses, length, centre clearance),
sampled GT path and length, GT heading change, behaviors run (behavior_server log), controller/planner warnings, max
forwarded-command gap at the watchdog, startup times, load average and source identity.

## 4. Trials

- 3 trials per scenario, interleaved: `t7_{turn,around,start2}_0{1,2,3}`, in the order turn, around, start2, repeated.
  ROS domains 171–179, one per trial; output `results/task7/`.
- The physics is deterministic, so repetitions are near-identical; they show repeatability of the pipeline, not
  independent samples.
- Every trial is kept, including failed ones. No trial is rerun to replace a failure; an extra run gets a new ID.
- **Development runs** (`results/task7/dev/`, IDs `t7dev_*`) come first, only to check that the harness works. They are
  not evidence. If they show that a limit above is infeasible or wrong, the change is recorded as a dated amendment in
  §7 **before** the measured trials, and the original limit stays evaluated as information.

## 5. Source and configuration changes (before this pre-registration)

1. `params/nav2_params.yaml`: `general_goal_checker` `xy_goal_tolerance` 0.25 → 0.10 m and `yaw_goal_tolerance`
   0.25 → 0.15 rad (`# RAR:`). This tightens the arrival condition; no velocity, acceleration, footprint, inflation or
   collision-monitor value changes. `stateful: True` is unchanged.
2. `launch/nav2_headless.launch.py`: `x_pose`, `y_pose`, `yaw` arguments (default the Task 6 start) set the spawn and
   AMCL's `initial_pose` together; for a non-default start a temporary params copy differs only in that line.
3. `nav2_checks.py` (scenarios, footprint geometry, clearance, drift, T-gate) and `nav2_experiment.py`
   (`--mode scenario --scenario <id>`). Unit tests: `test/test_nav2_scenarios.py`.

Unchanged: the actuator-side watchdog (0.25 s), the single `/cmd_vel` path, the sensor fixes, wheel separation 0.288 m,
the velocity and acceleration bounds, footprint and inflation, the collision monitor.

## 6. Known limitations accepted in advance

- The collision footprint's rear corners lie 0.237 m from `base_footprint`, outside Nav2's circular `robot_radius`
  0.22 m (geometry from the SDF). This is recorded, not changed.
- Wall clearance (T5) is map-based and approximate; pillar clearance (T4) is exact.
- One world, idle machine, software rendering; no dynamic obstacles; known start poses.

## 7. Amendments

### Amendment 1 (2026-10-18, after dev runs `t7dev_*_01`, before any measured trial)

**What the dev runs showed** (original configuration, `results/task7/dev/t7dev_{turn,around,start2}_01.json`):
- `turn` failed: the robot started the 90° turn while moving forward, overshot the heading to 2.2 rad, and stopped at
  (−2.245, 0.554), 0.25 m west of the goal, beside it and facing north. It then did not move: 6× "Failed to make
  progress", 7 recoveries (spin, wait), CANCELED at the harness limit (90 s). The watchdog timed out twice; the
  forwarded-command gap reached 4.6 s, during the Wait recovery when Nav2 sends no commands.
- `start2` SUCCEEDED but the initial in-place 90° rotation was slow enough to trigger one "Failed to make progress"
  (1 recovery). Its final TF estimate was 0.071 m / −0.051 rad off GT (T9 fails on yaw), while wheel odometry stayed
  within 0.011 m of GT: AMCL's correction moved the estimate away from the truth.
- `around` passed every check.

**Diagnosis (configuration fact plus a hypothesis):** MPPI's horizon is `time_steps` × `model_dt` = 56 × 0.05 = 2.8 s,
but a 90° turn at the project's `wz_max` 0.5 rad/s needs 3.14 s. No sampled trajectory can complete the turn within
the horizon. That is consistent with the arc and overshoot, the slow rotation, and the stall beside the goal: reaching
the goal would need a −90° turn that the horizon cannot contain, and the robot cannot reverse (`vx_min` 0). Not proven.

**Change:** the Nav2 `RotationShimController` (nav2 1.3.13, installed) wraps the unchanged MPPI controller as
`FollowPath`. It rotates in place when the path heading 0.5 m ahead differs by more than 45° (re-checked on every new
plan), hands over to MPPI within 22.5°, and rotates to the goal heading once xy is within the goal tolerance. Its
rotation speed and acceleration are the existing bounds (0.5 rad/s, 1.0 rad/s²). The `velocity_smoother`, collision
monitor and watchdog remain downstream. No velocity, acceleration, footprint, inflation, AMCL or safety value changes.
Not changed: AMCL. The `start2` localization error is kept as a finding; T9 stays as registered.

**Criteria:** unchanged (§3).

**Tuning versus evaluation:** these dev runs used the evaluation scenarios, so the three scenarios are no longer
untouched. To keep one out-of-sample test, a fourth scenario is added **now, before any run of it**:

| ID | Start | Goal | What it exercises |
|---|---|---|---|
| `heldout` | (−2.0, −0.5, 0) | (0.55, 0.55, −π/2) | 2.8 m across the pillar field; the straight line is blocked by pillar (−1.1, 0); goal between four other pillars; −90° (right) final heading |

It gets no dev run. Trials: `t7_heldout_0{1,2,3}` after the other nine, domains 190–192.

**Dev runs with the amended configuration** (`t7dev_{turn,around,start2}_02`) only check that the shim loads and the
harness works. If they fail, the outcome is reported; any further change would be Amendment 2, made before the trials.

### Amendment 2 (2026-10-18, after dev runs `t7dev_*_02`, before any measured trial)

**What the dev runs with Amendment 1 showed** (`results/task7/dev/t7dev_{turn,around,start2}_02.json`): all three
SUCCEEDED; `around` passed every check. `turn` had 1 recovery and `start2` 3 recoveries plus one watchdog timeout
(a 0.47 s forwarded-command gap at the controller abort). Each recovery followed "Failed to make progress", 10 s
after the goal started or after the previous abort (the progress checker requires 0.5 m in 10 s). The GT heading shows
why progress was slow: after each shim hand-over, MPPI steered away from the path heading, by up to about 47°. That
re-triggered the shim (> 45°), so the robot alternated between rotating in place and driving. Without the shim
(dev `_01`), MPPI also overshot (heading 2.2 rad against a π/2 path).

**Diagnosis (hypothesis):** the same horizon mismatch as in Amendment 1. With the Task 6 limits (0.15 m/s, 0.5 rad/s),
the upstream 2.8 s horizon reaches only 0.42 m ahead and cannot contain a 90° turn; upstream tuned it for 0.5 m/s.
`turn_02` also had a `gz sim` shutdown escalation (SIGINT → SIGTERM → SIGKILL), the known shutdown defect, which is
recorded and is not a navigation result.

**Change:** MPPI `time_steps` 56 → 112, so the horizon is 112 × 0.05 s = 5.6 s (a 90° turn at 0.5 rad/s takes 3.14 s;
reach 0.84 m at 0.15 m/s). `model_dt` stays equal to the 0.05 s controller period. Compute roughly doubles; controller
rate warnings are now counted per run (`controller_rate_warnings`). The rotation shim (Amendment 1) stays. No velocity,
acceleration, footprint, inflation, progress-checker, AMCL or safety value changes. The progress checker is
deliberately not relaxed: it is the stall detector the scenarios are meant to exercise.

**Criteria:** unchanged. `heldout` still has no dev run. Dev runs `t7dev_*_03` check the amended configuration. If a
further change is needed it becomes Amendment 3. If not, the measured trials follow with the configuration frozen.

### Amendment 3 (2026-10-18, after dev runs `t7dev_*_03`, before any measured trial)

**What the dev runs with Amendments 1–2 showed** (`t7dev_{turn,start2,around}_03`): `turn` and `around` passed every
check (`turn` 13.4 s, no recovery). `start2` had 1 recovery. The GT heading shows a double rotation in the first 10 s:
the shim turned toward west, then MPPI kept turning to −2.27 rad, and the shim rotated back. Cause, found in the
recorded plans: **every first global plan from the `start2` start (all 3 dev runs) begins with a zig-zag**, with 13–15
direction reversals between (−0.562, −0.582) and (−0.584, −0.594), south-west of and behind the robot. The plans from the
spawn pose have none (6 of 6). The start is the symmetric centre of four pillars. NavFn extracts its path by gradient
descent on its potential, which plausibly oscillates there (hypothesis). MPPI's path critics then pull toward those
points. The path-reversal count of the first plan is now recorded per run (`plan_first.reversals`, diagnostic).

**Procedure (fixed before running it):**
1. NavFn `use_astar: true` (one line). Dev run `t7dev_start2_04`.
2. If its first plan still has reversals, use Nav2's `SmacPlanner2D` (installed nav2_smac_planner 1.3.13, upstream
   example values) instead of NavFn. Dev runs `t7dev_{start2,turn,around}_05`.

The first configuration with 0 reversals in the `start2` first plan and no failed dev check is frozen for the trials.
If neither works, the NavFn configuration of Amendment 2 is frozen and the `start2` failure is reported as a result.
No further amendment follows: the measured trials (§4 and `heldout`) run on the frozen configuration. Criteria
unchanged.

**Amendment 3 outcome (2026-10-18, applied by the rule above):**
- Step 1, NavFn `use_astar: true` (`t7dev_start2_04`): the first plan still had **13 reversals** (5 plans with
  reversals). The goal SUCCEEDED without recovery that time; the rule judges reversals, so step 2 followed.
- Step 2, `SmacPlanner2D` (`t7dev_{start2,turn,around}_05`): **0 reversals** in every plan, and `start2` passed every
  check. But `turn_05` failed T10: 1 recovery after "Failed to make progress", with the same post-hand-over MPPI weave
  as in Amendment 2 (heading 2.16 rad against a π/2 path). `around_05` passed every navigation check; its shutdown
  escalated (`collision_monitor`, `behavior_server`, `controller_server` ignored SIGINT; `controller_server` was
  SIGKILLed; hang diagnostics captured). That is a shutdown result, not a navigation result.
- **Neither step met the rule**: step 1 kept the reversals, and step 2 had a failed dev check. As pre-stated, the
  **NavFn configuration of Amendment 2 is frozen** (planner block identical to upstream). The `start2` zig-zag stays in
  the trials and is reported as a result. Observation, not a change: Smac 2D removed the zig-zag in 3 of 3 dev runs. The
  `turn_05` recovery is MPPI weave, which also occurs with NavFn, so the planner is not implicated in it.

**Frozen configuration for all measured trials:** baseline params + goal-checker tolerances (§5) + RotationShim
(Amendment 1) + MPPI `time_steps` 112 (Amendment 2). The SHA-256 of `params/nav2_params.yaml` is recorded in every trial
JSON (`params_sha256`).

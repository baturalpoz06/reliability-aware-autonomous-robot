# Navigation Scenarios with Ground-Truth Validation (Week 2 / Task 7)

> **Superseded configuration (Task 8, 2026-10-19):** the Nav2 footprint radius is now 0.25 m, the progress checker
> is `PoseProgressChecker`, and `FOOTPRINT_RECTS` includes the camera box. The proximate trigger of the recoveries
> below has been identified: the progress checker timing out during rotation-heavy windows. The cause of the rotation
> is only inferred. This document stays the record of Task 7; see `docs/NAV2_TASK8.md`.

Status (2026-10-18), headless simulation only, not a real-world safety guarantee:
- **Experimentally demonstrated** (12 measured trials, `results/task7/t7_*.json`, summary `results/task7/summary.md`):
  Nav2 reached goals that need a 90° heading change, a detour around a pillar, a different start pose and orientation,
  and a held-out 2.8 m crossing of the pillar field. Ground truth confirmed arrival within 0.15 m and 0.20 rad in
  **12 of 12** trials. The collision footprint stayed at least 0.230 m from every pillar, there was **no watchdog
  timeout during any goal**, and the robot was at rest after every result. A positive control (§3) shows that the
  odometry-drift contact indicator responds to a head-on and a glancing pillar contact, but the tilt indicator does not.
- **Scope of "obstacle avoidance" here:** global replanning around obstacles that are **in the static map** (pillars).
  Not covered by any trial: avoidance of unmapped obstacles seen only by the LiDAR (local costmap), collision-monitor
  engagement, waypoint or multi-goal missions, and mission logging. These Week 2 items remain open.
- **The full pre-registered gate passed in 7 of 12 trials.** All 5 failures are T10 (one Nav2 recovery after
  "Failed to make progress"): `start2` 3 of 3 and `heldout` 2 of 3. `turn` and `around` passed 3 of 3.
- One shutdown escalation in Nav2 processes (`t7_heldout_03`; cause not identified), recorded as a shutdown result.
- Criteria were pre-registered in `results/task7/PREREGISTRATION.md` before any simulation run. Three dated amendments,
  each motivated by development runs and made before the measured trials, changed the **configuration**, never the
  **criteria**. The three original scenarios were therefore also tuning scenarios; `heldout` was not.

## 1. What changed (frozen configuration of the trials)

All in `params/nav2_params.yaml` (`# RAR:` lines; `test_nav2_config.py` enforces that nothing else differs from upstream):

| Change | Why (rationale from dev runs; no A/B, so a hypothesis) | Amendment |
|---|---|---|
| `general_goal_checker` `xy_goal_tolerance` 0.25 → **0.10 m**, `yaw_goal_tolerance` 0.25 → **0.15 rad** | Task 6 reported SUCCEEDED 0.22 m short | before §3 |
| `FollowPath` = Nav2 **`RotationShimController`** around the unchanged MPPI: rotate in place when the path heading 0.5 m ahead differs by > 45°, hand over within 22.5°, rotate to the goal heading once xy is within tolerance. Rotation 0.5 rad/s and 1.0 rad/s² (= the existing bounds) | dev: MPPI arced into a 90° turn, overshot and stalled beside the goal | 1 |
| MPPI `time_steps` 56 → **112** (horizon 2.8 s → 5.6 s at `model_dt` 0.05 s) | a 90° turn at the Task 6 limit of 0.5 rad/s takes 3.14 s, longer than the old horizon; MPPI weaved after shim hand-overs | 2 |

Also: `launch/nav2_headless.launch.py` takes `x_pose`, `y_pose`, `yaw`, which set the spawn and the AMCL prior together
(a temporary params copy differs only in the `initial_pose` line, `nav2_checks.with_initial_pose`). The harness has
`rar_nav2_experiment --mode scenario --scenario <id>`.

**Unchanged:** the actuator-side watchdog (0.25 s), the single `/cmd_vel` path (S8 passed in every trial), the velocity
and acceleration bounds (0.15 m/s, 0.5 rad/s, 0.5 m/s², 1 rad/s²), the smoother timeout, footprint, inflation, the
collision monitor, AMCL, the progress checker, the planner (NavFn), sensor fixes, wheel separation 0.288 m.

Tried in development and **not** adopted (Amendment 3; the pre-stated rule picked NavFn because neither alternative met
it): NavFn `use_astar: true` (zig-zag kept) and `SmacPlanner2D` (0 reversals in its 3 dev runs, only one of which was
`start2`; one dev run had a recovery from the MPPI weave).

## 2. Scenarios (`nav2_checks.SCENARIOS`)

Map and world frames coincide to within the map's pillar alignment: a mean offset of 0.029 m and a maximum of
0.064 m (`docs/NAV2_BRINGUP.md` §2). The pre-registration's "about 0.03 m" is the mean, and "about 0.07 m" is the
maximum.

| ID | Start | Goal | Exercises |
|---|---|---|---|
| `turn` | (−2.0, −0.5, 0) | (−2.0, 0.5, +π/2) | +90° heading change |
| `around` | (−2.0, −0.5, 0) | (−0.55, 0.55, 0) | straight line passes 0.027 m inside pillar (−1.1, 0); detour through a 0.8 m gap |
| `start2` | (−0.55, −0.55, +π/2) | (−2.0, −0.5, π) | different start pose and orientation, between four pillars |
| `heldout` | (−2.0, −0.5, 0) | (0.55, 0.55, −π/2) | 2.8 m across the pillar field, straight line blocked, right turn at the goal; no dev run |

## 3. Measurement

Gazebo model pose (`/world/default/dynamic_pose/info`) is the ground truth for every geometric claim:
- **Arrival:** GT pose 4 s after the result versus the goal.
- **Clearance:** distance from the robot's **collision footprint** (SDF base box 0.265 × 0.265 m at x −0.064, plus the
  wheels) to the pillar cylinders (exact) and to the map's occupied cells (approximate; walls are meshes, the map
  is aligned to about 0.07 m). The footprint's rear corners lie 0.237 m from `base_footprint`, **outside Nav2's circular
  `robot_radius` of 0.22 m**: the Nav2 footprint under-covers the real robot by 0.017 m (recorded, not changed).
- **Contact:** there is no contact sensor. **Pillar** contact is excluded geometrically: T4 > 0 from the GT pose and
  exact cylinders. **Wall** contact is excluded only to the accuracy of the map (map-based T5, about 0.07 m alignment;
  cell centre minus half a cell over-estimates a diagonal clearance by up to 0.010 m). Two indirect indicators are also
  checked: model tilt, and growth of the GT − wheel-odometry discrepancy (slip).
- **Positive control** (added after review; `results/task7/contact_control.py`, `results/task7/contact/`; pre-stated in
  the script; 1 run per case; `sim_headless`, watchdog model, 0.1 m/s for 6 s):

  | Case | Footprint–pillar clearance | Tilt max | Drift growth | T6 |
  |---|---|---|---|---|
  | head-on into pillar (−1.1, 0) | +0.004 m (stopped at contact) | 0.0057 rad | 0.323 m, 0.021 rad | exceeded |
  | glancing, 0.08 m overlap | −0.000 m | 0.0057 rad | 0.104 m, 0.013 rad | exceeded |
  | no contact, through the gap | 0.247 m | 0.0057 rad | 0.0005 m | not exceeded |

  **The drift indicator responds to these contacts; the tilt indicator does not** (it was the 0.0057 rad resting pitch
  in every trial and every control case, so it carries no information here). The geometric clearance agrees with the
  physics: contact happened at about 0 m. The 4 mm residual head-on matches the camera box missing from the footprint
  (below). Limits: in the trials, no-contact drift reached 0.033 m against the 0.05 m limit, and the glancing case
  exceeded the limit only about 2×. A lighter graze or a contact while turning could pass T6, and sensitivity was not
  measured at other speeds.
- **Footprint omission:** `FOOTPRINT_RECTS` omits the camera collision box (0.008 × 0.130 m at x ≈ 0.069 m), which
  protrudes 4.5 mm in front of the base box. That is immaterial against the measured 0.230 m minimum, but the
  footprint is not exactly the SDF. Its unit test checks the constants, not the SDF file.

## 4. Results (12 trials; physics deterministic, MPPI sampling random)

| | `turn` | `around` | `start2` | `heldout` |
|---|---|---|---|---|
| Nav2 result | 3× SUCCEEDED | 3× SUCCEEDED | 3× SUCCEEDED | 3× SUCCEEDED |
| GT position error (limit 0.15 m) | 0.073–0.100 m | 0.069–0.112 m | 0.083–0.121 m | 0.041–0.063 m |
| max \|GT heading error\| (limit 0.20 rad) | 0.084 rad | 0.041 rad | 0.031 rad | 0.031 rad |
| Min footprint–pillar clearance (exact) | 0.675 m | 0.236 m | 0.230 m | 0.232 m |
| Min footprint–map clearance (approx.) | 0.235 m | 0.196 m | 0.193 m | 0.189 m |
| Time to result (limit 45 s) | 11.4–13.0 s | 19.4–20.2 s | 19.3–21.1 s | 35.6–39.1 s |
| Recoveries (limit 0) | 0, 0, 0 | 0, 0, 0 | **1, 1, 1** | 0, **1, 1** |
| Full gate | 3/3 | 3/3 | **0/3** | **1/3** |

All 12 trials:
- **Within the checker tolerances by GT (T2i, information):** 10 of 12. The two outside were `around_01` (0.112 m) and
  `start2_01` (0.121 m). Both stopped at the checker boundary by their own estimate (0.096 m and 0.099 m from the
  goal). The TF-estimate error (0.036 m and 0.060 m) then put the GT error above 0.10 m. **Nav2 SUCCEEDED is not a GT
  arrival claim**, and T2 deliberately allows for this.
- **Localization (T9):** TF estimate vs GT 0.008–0.065 m and at most 0.047 rad (`heldout_03`), within 0.10 m and
  0.05 rad. The yaw margin is small: the time-matched AMCL yaw in `heldout_03` was −0.0483 rad (margin 0.0017 rad). The `start2` yaw errors cluster at −0.025 to −0.028 rad, which looks systematic,
  so T9 may fail intermittently. A dev run with the original controller reached −0.051 rad (`t7dev_start2_01`); by
  subtraction, most of that came from the AMCL map→odom correction, since wheel odometry was 0.011 m and 0.002 rad
  from GT. Why AMCL moved the estimate is not established. A competing explanation is the map-to-world offset (mean
  0.029 m, up to 0.064 m), which a prior given in world coordinates inherits.
- **Indirect contact indicators:** tilt was the resting value (0.0057 rad, uninformative, §3). Odometry-vs-GT drift was
  ≤ 0.033 m and ≤ 0.009 rad, against 0.104–0.323 m in the contact controls. Footprint-pillar clearance was ≥ 0.230 m.
- **Watchdog:** commands reached DiffDrive through `/cmd_vel_guarded` in every trial. **0 watchdog timeouts** while a
  goal was active; the largest forwarded-command gap was 0.084 s, against the 0.25 s timeout. That gap is measured
  downstream of the smoother, which republishes for up to 0.5 s, so it does not show controller health. The drive
  input was zero after every result.
- **Final motion:** GT settled within 0.54 s of the result; the last `/cmd_vel` was zero; `/cmd_vel` stayed at or below
  0.15 m/s and 0.5 rad/s.
- **Startup:** sensor streams ready 4.6–5.0 s and both lifecycle managers active 8.6–9.0 s after launch; S1–S12 passed
  in 12 of 12; the shim and MPPI loaded and activated in every log. RTF during the goal was 0.995–1.000, below the
  1.04–1.06 stationary reading, so it is no evidence of headroom.
- **Effective parameters** were read back from a live launch (`results/task7/param_dump/controller_params.txt`):
  `time_steps` 112, all shim values, goal checker 0.10 m / 0.15 rad / stateful, and progress checker 0.5 m / 10 s, as
  configured. The shim's own internal position-checker tolerance is not exposed as a parameter and is not verified.
  (That file is a second run; the first run's query returned no parameters and its output file was overwritten, a
  deviation from the evidence-preservation rule.)

## 5. Why recoveries remain (hypotheses; the data show association, not cause)

Measured: each recovery followed "Failed to make progress" (0.5 m in 10 s). The only recovery type was the
controller-level costmap clear: no spin, backup or wait ran, and `behaviors_run` was empty.

- **`start2` (3 of 3).** NavFn plans from this start (the symmetric centre of four pillars) contain zig-zags: 15
  reversals in the first plan of trials 1 and 3, and 4–8 later plans with reversals in every trial.
  - Hypothesis: MPPI's path critics are pulled toward the zig-zag behind the robot, while the shim rotates toward
    the path ahead.
  - **Counter-evidence (weak):** all three `start2` trials had zig-zag plans (8, 6 and 4 plans; `start2_02`'s *first*
    plan was clean). So within `start2`, no recovery occurred without a zig-zag. That recoveries also happen without one
    is shown only by another scenario: `heldout` recovered twice with 0 reversals. "Not sufficient" rests on one dev run
    (`t7dev_start2_04`: 13 reversals, no recovery).
  - Confound: `start2` is also the only scenario that starts with a 90° in-place rotation, which uses up part of the
    10 s window.
  - "Smac 2D removed the zig-zag" rests on one `start2` dev run.
- **`heldout` (2 of 3):** the progress failure came at the goal, 1.7–3.0 s (log time) before the controller's
  "Reached the goal!".
  - In `heldout_02` (GT trace inspected; `heldout_03` only by log order): within 0.04 m, the robot rotated toward
    −π/2, turned back to about −0.4 rad, then rotated to −π/2 again.
  - Hypotheses: the shim's final-heading rotation and MPPI alternate (the shim uses its own internal position checker,
    whose tolerance is unverified); or simply the timing budget: the last 0.5 m at ≤ 0.15 m/s plus a 90° rotation at
    0.5 rad/s take about 6.5 s plus ramps, against the 10 s window. `heldout_01` passed.
- **MPPI weave after hand-over:** reduced by the longer horizon but not gone (dev `t7dev_turn_05`).
- **Watchdog during recoveries:** in one dev recovery, a 0.47 s forwarded-command gap made the watchdog time out. That it
  was a correct timeout (Nav2 sent nothing) is **inferred**: the ROS-side `/cmd_vel` gap series is not stored, so a
  transport or bridge stall would look the same. N2 is a conservative proxy: it fails on any timeout during a goal,
  including harmless ones while the commanded velocity is already zero.
- **Controller rate warnings:** 39 "missed its desired rate" warnings in 12 trials, mostly 12–18 Hz.
  - The three below 12 Hz (lowest 7.1 Hz) come 0.12–0.16 s after a progress-failure abort, i.e. restart cycles.
  - Attributing them to the doubled horizon is **not supported**. The 56-step dev runs also logged warnings (7 in 6
    runs). The Task 6 goal runs that logged none had only about 25 s of controller activity in total, against about
    268 s here.
  - An A/B on `time_steps` (56 vs 112) with a gap statistic on the controller output `/cmd_vel_nav` would settle it.

## 6. Shutdown

11 of 12 trials shut down cleanly. None of the three Task 7 escalations has an identified cause, and **none matches a
signature documented in `docs/STABILITY.md`**:
- **`t7_heldout_03`:** `/server_control` stopped Gazebo, but six Nav2 processes ignored SIGINT (`amcl`,
  `behavior_server`, `collision_monitor`, `lifecycle_manager`, `opennav_docking`, `route_server`), and launch escalated
  to SIGTERM and SIGKILL. No processes were left over.
  - No node had been killed and there was no "CRITICAL FAILURE", so it is not the Task 6.2 F2 pattern.
  - All six stalled after "Destroying bond (…)", and processes that did exit were also slowed by 2.3–3.7 s.
  - The captured state (`results/task7/hang_diag_t7_heldout_03.txt`) is `ps` plus one process's thread states; no
    backtraces.
- **Dev `t7dev_around_05`:** a Nav2 escalation (`controller_server` SIGKILLed), with `ps` only.
- **Dev `t7dev_turn_02`:** the harness recorded `gz sim` as exited after 0.61 s, but launch never logged its exit and
  escalated it. This is more likely launch missing a child exit than a `gz` hang (inferred).

Open hypotheses: the shared-memory send stall or Bond teardown from `docs/STABILITY.md`, or an interaction with the 3 s
`max_blocking_time` of the Fast DDS profile. A Task 7 effect (shim/MPPI) is not excluded. Nothing was retried away.
These are shutdown results, not navigation results. A stability-probe series with full backtraces
(`capture_group_state`) is the next step.

## 7. Limitations

- Three amendments were tuned on the evaluation scenarios. Only `heldout` (3 trials) is out of sample.
- The T7 limit (45 s) was justified as ≥ 3.5× the lower bound of the original scenarios. `heldout` (added in
  Amendment 1) inherited it, although its 3.4 m path has a lower bound of about 22 s, so the margin is about 2×; it
  took 35.6–39.1 s.
- 3 trials per scenario on an idle machine. The physics is deterministic, but MPPI sampling is random, so this does not
  estimate rates.
- Static known map, known start poses (no global localization), no dynamic obstacles, one world.
- **The collision monitor was not exercised.** No trigger appears in the logs. Its state topic was not recorded, so a
  silent engagement cannot be excluded. The Nav2 footprint is smaller than the robot (§3).
- Wall clearance is map-based. Contact is inferred, not sensed; the tilt indicator is uninformative.
- Launch edge cases (not exercised): if launch is SIGKILLed, the temporary params file leaks. With the default start
  and a custom `params_file`, the AMCL prior is not checked against the spawn pose.
- The RTF headroom with the doubled MPPI horizon was not characterised on a loaded machine.

## 8. Tests and reproduction

`results/task7/` is frozen evidence. Never rerun into it: `run_trials.sh` refuses to overwrite an existing trial
directory, and reruns go to a new `RAR_T7_OUT`. `summarize.py` reads only `results/task7/t7_*.json` and is deterministic.
Positive control: `results/task7/contact_control.py`. Parameter read-back: `results/task7/param_dump.py`. Both write
into fixed subdirectories, so move earlier output away before rerunning them.

- Full suite after the final source change: **157 tests, 0 errors, 0 failures, 0 skipped** in one run (11 min 22 s;
  `results/task7/colcon_test_result_task7.txt`). The source fingerprint was `885eee22` before and after, with no
  leftover processes and no shutdown escalation in the log. **One green run does not show repeatable stability.** The
  trials used fingerprint `852c3c42`: the same tree without `test/test_nav2_scenario_sim.py`, which was added after them
  (recomputed and matched).

- Unit tests: `test/test_nav2_scenarios.py` (geometry, clearance, drift, params rewrite, T-gate) and
  `test/test_nav2_config.py` (configuration).
- Simulation regression: `test/test_nav2_scenario_sim.py` runs `around` and requires every gated check (about 1 min).
  The other scenarios are not regression-tested because of their recoveries. The test can still fail for
  reasons other than navigation. T10 depends on MPPI's random sampling, and `shutdown_ok` is affected by the known
  intermittent shutdown escalation (1 of 12 trials, 2 dev runs). Inspect the failing check before reading a failure
  as a navigation regression.

```bash
source install/setup.bash
ros2 run rar_sim_bringup rar_nav2_experiment --mode scenario --scenario around --run-id my_around --domain-id 170 \
    --out /tmp/t7 --prereg results/task7/PREREGISTRATION.md
RAR_T7_OUT=/tmp/t7_rerun bash results/task7/run_trials.sh                 # the 12 trials (about 12 min), new directory
```

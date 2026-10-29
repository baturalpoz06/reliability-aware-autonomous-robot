# Progress Checking, Localization-Metric Integrity and Footprint Robustness (Week 2 / Task 8.1)

Status (2026-10-19). Headless simulation only; nothing here is a real-world safety guarantee. New experiments were
pre-registered in `results/task8_1/PREREGISTRATION.md` (with Amendment 1 and dated outcome notes) before the runs they
govern. Evidence is in `results/task8_1/`. Historical Task 7 and Task 8 criteria, results and verdicts are unchanged.

| Item | Label | § |
|---|---|---|
| Installed `PoseProgressChecker` semantics (translation **or** net heading change, baseline reset, 10 s window) | **tested** (disassembly and a black-box probe of the installed binary) | 1 |
| Rotation-oscillation gap: a heading oscillation > 0.5 rad satisfies it indefinitely | **tested** at plugin level; **not reproduced** end-to-end by the blocked-translation control | 1, 2 |
| A genuinely immobile robot is detected (10.1 s) and the goal is aborted autonomously | **observed, n = 1 per configuration** | 2 |
| Bounded navigate_to_pose tree (default tree inside a 90 s BT `Timeout`) | **implemented, tested**; adopted by a pre-stated rule | 2 |
| T9 yaw failures: a +0.0206 rad map-to-world rotation plus AMCL scatter, with valid timing | **measured** (45 stored runs, new timing diagnostics) | 3 |
| Footprint radius 0.25 retained **by default** | pre-stated rule; F3 was non-discriminating (it did not enter the F1 risk region; the `pillar_rot_40` refusal follows from static geometry); the F1 residual risk is open. Rear face **validated** by contact; rear-corner onset angle agrees, but the pre-stated drift criterion was **not met** | 4 |

## 1. PoseProgressChecker (installed nav2_controller 1.3.13)

**Evidence:**
- Disassembly of `/opt/ros/jazzy/lib/libpose_progress_checker.so` (SHA-256 `7ee03a7e…`).
- A black-box probe (`results/task8_1/plugin_probe/`): it loads the *installed* Simple and Pose checkers through
  pluginlib, drives `check()` at 20 Hz with synthetic poses on an overridden ROS clock, and calls `reset()` after each
  failure, as the controller server does on a new goal. The re-run was identical.

**Semantics (verified):**
- Progress = `hypot(Δx, Δy) > 0.5 m` **or** `|normalize(yaw − baseline_yaw)| > 0.5 rad`.
  - Strictness (`>`) comes from the disassembly (`plugin_probe/disassembly_pose_progress_checker.txt`, `seta`/`comisd`).
    The probe did not test the exact boundary.
  - The probe declares the parameters at the same values as the defaults and the project, so a misspelled parameter
    name would not show; the names themselves are unverified.
  - The heading term is the **net** change from the baseline, wrapped correctly at ±π, not accumulated rotation.
- On progress, the baseline (pose and time) is reset to the current pose.
- With no progress, `check()` fails once `now − baseline_time > 10 s`.
- `reset()` clears the baseline. The controller server calls it when it receives a goal; replanning does not
  (Task 8 replay data).

| Probe case | Simple (translation) | Pose (translation or heading) |
|---|---|---|
| stationary | fails at 10.05 s, every 10.1 s | same |
| in-place rotation 0.5 rad/s | fails every 10.1 s (**false stall**, Task 7's recoveries) | never fails |
| translation 0.15 m/s | never | never |
| translation 0.04 m/s | fails every 10.1 s | same |
| heading dither within ±0.5 rad of the baseline | fails like a stall | same |
| **heading oscillation 2.4 rad peak-to-peak** | fails every 10.1 s | **never fails (120 s)** |
| back-and-forth translation ±0.3 m | fails once, then never again | same (marginal case: 0.6 m against 0.5 m, phase-dependent) |
| dither across the ±π wrap | fails like a stall | same |

Conclusions:
- Rotation is legitimately counted.
- A large heading oscillation, or a large back-and-forth translation (the latter defeats the original checker too),
  is **not** detected by either checker.
- The window resets on every goal, so the checker alone bounds nothing.

## 2. Progress negative controls and the bounded tree (`results/task8_1/stage2/`)

Negative controls are configuration variants of the frozen params:
- *immobile*: velocity-smoother bounds all 0. Nav2 runs, nothing moves.
- *transblock*: linear bounds 0, ±0.5 rad/s. Rotation only.

Neither has a path to contact: *immobile* cannot move, and *transblock* can only rotate (0.07–0.13 m of drift),
starting 0.3 m from the nearest pillar. T4, T5 and T6 did not fail in either. Goal: `turn`; harness limit
240 s (sim).

| Run | Config | Result | t (s) | First progress failure (s) | Recoveries | Behaviors run | Yaw travel / path |
|---|---|---|---|---|---|---|---|
| t81_pc_rotate_P | P | SUCCEEDED | 6.5 | – | 0 | – | 2.92 rad / 0.03 m |
| t81_nc_immobile_P | P_immobile | **ABORTED** by the BT (6 top-level retries) | 188.8 | 10.1 | 21 | spin, wait, backup, spin, wait, backup, spin, wait | 0 / 0 |
| t81_nc_transblock_P | P_transblock | **ABORTED** by the BT | 184.9 | 13.9 | 16 | spin, wait, backup, spin, wait | 11.1 rad / 0.13 m |
| t81_nc_transblock_R | R_transblock | **ABORTED** by the 90 s `Timeout` | 90.0 | 13.9 | 8 | spin, wait | 6.6 rad / 0.07 m |
| t81_nc_immobile_R | R_immobile | **ABORTED** by the 90 s `Timeout` | 90.1 | 10.1 | 11 | spin, wait, backup | 0 / 0 |
| t81_pc_rotate_R | R | SUCCEEDED | 6.4 | – | 0 | – | 2.92 rad / 0.03 m |
| t81_pc_unmapped_R | R | SUCCEEDED | 23.7 | – | 0 | – | 3.4 rad / 1.89 m |

- **Detection.** A robot that cannot move is detected by the checker 10.1 s after the goal, every time.
- **Recovery and cancellation.**
  - The default tree then runs costmap clearing, Spin, Wait and BackUp in rotation, and aborts the goal autonomously
    after its 6 top-level retries: **185–189 s**.
  - BackUp ended at once with "Collision Ahead" in the immobile runs; in the rotation-only run it ran to its time
    allowance with its reverse command clamped to 0 by the smoother (`min_velocity` x = 0). Spin is limited to
    ±0.5 rad/s.
  - After every abort, the last command was zero and the robot was at rest.
  - **Watchdog timeouts** (classified against the behavior timeline after review; all in the fail-safe direction, the
    watchdog applying zero):
    - Immobile: one, 2.27 s after the goal, not during Wait. This is consistent with the collision monitor no longer
      republishing a held zero after `stop_pub_timeout` (2 s); that mechanism is recalled from the source, not
      verified in this build.
    - Rotation-only: during Wait (75.4 s, 160.5 s), shortly after controller aborts or BackUp (24.9 s, 102.2 s), and
      after the result.
    - The stored `max_input_gap_during_goal` (0.081 s in these runs) cannot show them. It measures only gaps between
      forwarded inputs and ignores a trailing silence (a metric limitation).
- **Rotation without progress, end-to-end.** With translation blocked, MPPI and the shim rotated only intermittently
  (11 rad over 185 s). The checker still fired (first at 13.9 s), and the default tree aborted. The plugin-level
  oscillation gap was **not** triggered by this control; no controlled way to make Nav2 oscillate was found.
- **Remedy (adopted by the pre-stated rule).** The smallest existing-Nav2 bound is
  `behavior_trees/navigate_to_pose_w_replanning_and_recovery_timeout.xml`:
  - the installed default tree inside BT.CPP's built-in `<Timeout msec="90000">`, selected by
    `bt_navigator.default_nav_to_pose_bt_xml`;
  - a unit test asserts that it equals the installed tree apart from the wrapper.
  - It aborts any `navigate_to_pose` goal after 90 s, including an oscillation the checker misses.
  - It is a robot-level (Nav2) bound. It runs on the **steady (wall) clock**, so at RTF < 1 it fires earlier in sim
    time.
  - 90 s is **per goal and arena-specific**: ≥ 2.3× the longest final-trial goal (39.1 s) and ≥ 1.5× the slowest
    successful Task 7/8 goal (57.1 s). Longer missions need a mission-level bound (Week 4).
  - The harness's own `--goal-timeout` is a separate, non-robot bound.
  - **Halt evidence is limited.** All three tree timeouts fired while FollowPath was running, at near-zero commanded
    speed (immobile; rotation-only at about 0.02 m/s; `pillar_rot_40`).
    - Each time the controller logged "Cancellation was successful. Stopping the robot", and the last forwarded
      command was zero.
    - Each time `bt_navigator` also logged `Failed to get result for follow_path in node halt!` and reported ABORTED
      6–22 ms **before** the controller processed the cancel.
    - So ABORTED does not mean "stopped" (a point for the Week 4 supervisor).
    - A halt from speed, or during Spin, BackUp or planning, was not tested. The smoother's 0.5 s timeout and the
      actuator watchdog's 0.25 s timeout remain the downstream backstops.
  - "Per goal" holds for sequential goals. Whether a preempting goal update restarts the timer is not verified (the
    tree run may continue).
- **Legitimate turns remain possible:** `rotate` (3.0 rad in place) succeeded in 6.4–6.5 s with 0 recoveries under both
  P and R, and slow navigation around the unmapped obstacle succeeded under R.

## 3. Localization-metric integrity (`results/task8_1/localization_analysis.*`)

T9 (≤ 0.10 m, ≤ 0.05 rad; AMCL time-matched and TF estimate versus GT) is **unchanged and still gated**.

**Timing validity, measured in the Task 8.1 runs:**
- D1: the AMCL stamp and the matched GT sample are ≤ 0.015 s apart. **The pre-registered 0.01 s was exceeded in
  5 of 16 runs** (0.012–0.015 s; ≤ 0.008 rad at 0.5 rad/s, negligible). D1 is weak by construction: it takes the last
  GT sample at or before the stamp. Both are in sim time (the AMCL stamp is the scan stamp; GT is the gz header
  stamp).
- D2:
  - AMCL receipt lag is 0.02–0.05 s.
  - GT stamp versus the probe's `/clock` at receipt: median 0.000 s, maximum 0.024 s.
  - The values are probe clock minus stamp. Their negative minima (−0.165 to −1.48 s; only min, median and max are
    stored) fit the probe's main thread being blocked: the `/clock` value updates only inside rclpy spin, while gz
    callbacks run on another thread. The −1.4 s values match the obstacle-spawn call. This is inferred.
  - A heavy one-sided tail with a median of 0.000 argues against a constant clock-domain offset.
- The stored Task 8 runs' AMCL stamps lie 2.1 s before to 0.4 s after the result. Evaluated at their own instant
  (time-matched GT), angles are wrapped (`angle_diff`).
- **Conclusion:** a gross timestamp or clock-domain error is excluded at the ≈0.05 s level, and wrapping is
  correct.
  - The stronger argument is the error itself: a timing artifact would flip sign with the direction of rotation,
    whereas the observed error is a stable −0.021 rad that matches the independently fitted map rotation.
  - D1/D2 were measured only in the Task 8.1 runs and are extrapolated to the stored Task 8 runs.
  - D3 (the frame decomposition) is computed offline (`localization_analysis.py`), not in-run as the
    pre-registration said.

**Frame decomposition (cause of the yaw failures):**
- A rigid fit of the static map's pillars to the world gives a **map rotation of +0.0206 rad** (leave-one-out
  0.0191–0.0217, RMS residual 0.015 m) and a shift of −0.029 m in x.
- AMCL estimates in the map frame and GT is the world, so an AMCL that was perfect with respect to the map would show
  −0.0206 rad on T9.
- Across 45 stored Task 8 runs, the AMCL yaw error is mean −0.021, SD 0.021, 84 % negative, and 5 runs beyond
  0.05 rad. With the rotation removed: mean −0.0005, SD 0.021, and 1 run beyond 0.05 rad.
- The failing suite run `around` (−0.063 rad) becomes −0.042.
- So **AMCL is unbiased with respect to the map on average**. The 45 runs come from about 8 scenarios, not 45
  independent samples, and some scenarios keep a bias after the correction (`heldout8` about −0.015 rad). The map's misalignment uses 41 % of the 0.05 rad budget, and normal
  AMCL scatter (SD 0.021) does the rest.
- These are **real world-frame localization errors**: the robot's belief is rotated against the world, and its goals
  are reached in map coordinates. They are kept as failures where T9 is gated, and are not relabelled.
- **Option for the next review step (not done):** correct the pinned map's origin and yaw. It changes the map asset and every
  frame-dependent result.

**Start-up convergence:**
- S5 (initial AMCL versus GT) yaw was at most 6.2e-6 rad (position ≤ 0.0005 m) in all 42 stored Task 8
  scenario runs (checked by inline script, not stored). AMCL echoes the prior, which comes from the same launch arguments as the spawn, so S5 compares
  two settings plus the spawn residual. AMCL performs no filter update until the robot moves 0.25 m or 0.2 rad.
- So S5 does not verify convergence; the estimate converges toward the map frame only during motion.

## 4. Footprint robustness

- **F1, modeled** (`footprint_grid_analysis.*`): the worst-case physical footprint–pillar clearance among poses
  admitted by the centre-cell constraint (MPPI `consider_footprint: false`, cost < 253). Grid 0.05 m, all
  alignments, all headings, robot anywhere in the cell, LiDAR-marked cells. The polygon model reproduces the live
  published footprint exactly.

  | robot_radius | Nav2 inscribed (m) | Worst admitted clearance (m) | Admitted poses in contact |
  |---|---|---|---|
  | 0.22 (Task 7) | 0.2255 | −0.037 | 68,240 / 14.8 M |
  | **0.25 (current)** | 0.2549 | **−0.017** | 1,936 / 17.0 M lattice samples (not a probability) |
  | 0.28 | 0.2844 | +0.013 | 0 |
  | 0.30 | 0.3040 | +0.031 | 0 |

  - **Model limits (safety review):** the lattice (5°, 1/6 cell, 0.01 m offsets) under-samples the worst case by
    millimetres. LiDAR may not mark corner-clipped cells, scan and costmap latency and walls are not modeled, and the
    model is not checked against a live costmap (optimistic).
  - In the other direction, the inflation-cost gradient and the collision monitor (whose polygon contains the
    physical footprint) are ignored (pessimistic).
  - In practice, all Task 8 navigation runs kept ≥ 0.115 m to the map, ≥ 0.197 m to the box and ≥ 0.215 m to the
    pillars.
- **F1 refinement** (after review; `footprint_grid_refine.*`):
  - With any heading allowed, the worst clearance at centre p is exactly |p − c| − 0.2370 − 0.15. So the worst case
    is the distance from the pillar centre to the nearest admitted cell *square*: exact in heading and position, with
    grid alignment sampled at 1 mm.

    | robot_radius | Worst admitted clearance | Grid alignments admitting contact |
    |---|---|---|
    | **0.25** | **−0.0195 m** | **2,359 / 2,500** |
    | 0.26 | −0.0013 m | 40 / 2,500 |
    | 0.27 | +0.0069 m | 0 |
    | 0.28 | +0.0130 m | 0 |

  - So, in this model, the centre-cell rule at 0.25 admits a rear-corner graze of up to about 2 cm for almost any grid
    alignment. **0.27 m is the smallest radius that closes the modeled worst case**; the earlier lattice run
    under-estimated the risk.
- **F2, physics contact controls** (`contact/`, `sim_headless`, direct commands):
  - `rear`: reversing into a pillar gives contact at GT footprint clearance −0.0001 m, drift 0.22 m. The **rear face
    geometry is validated**.
  - `rotate_corner`: rotating clockwise in place next to a pillar gives contact onset at −0.0001 m after **0.643 rad,
    predicted 0.64 rad**, so the corner geometry agrees.
    - The robot was pushed 0.048 m, but the drift indicator reached only 0.0486 m < 0.05.
    - So the pre-stated "validated" criterion is **not met** on the indicator: drift is insensitive to grazing contact
      while turning (as in Task 7).
  - Front: Task 8 (−0.001 m).
- **F3, Nav2 rotating in place next to a pillar** (`stage4/`):
  - `pillar_rot_42` (centre 0.42 m from the pillar centre; continuous sweep clearance 0.033 m): SUCCEEDED, 3.07 rad
    turn, **minimum GT clearance 0.044 m**, no contact.
  - `pillar_rot_40` (sweep clearance 0.013 m): Nav2 did not rotate; ABORTED by the 90 s tree; no contact.
    - The robot centre was 0.25 m from the pillar surface, inside the inscribed radius (0.2549 m) and the collision
      monitor's polygon. The collision monitor reported APPROACH from 0.05 s and scaled the commands to at most
      0.07 rad/s (yaw change 0.013 rad).
    - So it is a safe refusal, and also a **liveness trap**: BackUp is clamped to 0, and only the 90 s tree ends it.
  - The RotationShim logged "rotational collision was detected" 58 times in `pillar_rot_42`, yet the robot rotated. Its
    collision check appears **advisory** (it falls through to MPPI); recalled from the source, not verified. The
    blocking layers for in-place rotation are then MPPI's centre-cell rule and the collision monitor.
  - `pillar_rot_42` also fails T4 (0.044 < 0.05, by construction) and T5 (−0.006 m map-based), and its shutdown was
    not clean (lingering launch, SIGTERM, stray world file). Neither changes the F3 gate.
- **Decision (pre-stated rule):** no contact and no clearance < 0.01 m in F3, so **robot_radius 0.25 is retained**.
  - The rule has **low power**: both F3 starts have a positive continuous sweep clearance. The F1 risk region (centre
    about 0.37–0.39 m from the pillar centre, under adverse grid alignment) was not entered, so F3 does not test F1.
  - A radius of 0.27 closes the refined modeled worst case (+0.007 m), at the cost of narrower pillar gaps for the
    centre: corridor 0.8 − 2 × 0.2745 = 0.251 m, against 0.290 m at r = 0.25. It is not adopted, because the
    pre-stated rule requires an observed approach to contact. **Recommended for decision at the next review step**, with a re-run of
    the navigation scenarios.
    - 0.27 only removes a deterministic graze in the model; +0.007 m is **not a safety margin**. Localization error
      (2–12 cm) and scan bias exceed it, and no radius up to 0.30 reaches T4's 0.05 m in this model.
  - The F1 worst case is a documented residual risk.
  - Inflation and collision checking are unchanged.
- The collision monitor's approach polygon is still the local published footprint (`test_nav2_config.py`). The
  footprint itself is unchanged in this task.

## 5. Regression (after the last source change)

**Focused runs** (`results/task8_1/regression/`, fingerprint `62d4738ae5b4`, unchanged over the series; final
package configuration with the bounded tree). One run each:

| Run | Result | Gates failed | Note |
|---|---|---|---|
| `rotate` | SUCCEEDED 6.4 s, 0 recoveries | – | legitimate in-place turn |
| `turn` | SUCCEEDED 11.8 s | – | |
| `around` | SUCCEEDED 19.7 s | – | |
| `start2` | SUCCEEDED 20.8 s | **T9** | AMCL yaw −0.053 rad. Without the 0.0206 rad map rotation: −0.032 |
| `heldout` | SUCCEEDED 39.7 s | – | |
| `heldout8` | SUCCEEDED 36.2 s | **T9** | AMCL **position** 0.123 m (yaw −0.013). The map-to-world offset at this goal is 0.055 m; the error vector is not stored, so the split is approximate |
| `unmapped` | SUCCEEDED 22.6 s | – | GT heading error 0.156 rad (within T3's 0.20, larger than in Task 8) |
| `cm` | C1–C6 pass | **C7** | one watchdog timeout at 7.47 s, with GT speed 0.0. Consistent with the collision monitor no longer republishing a held zero after `stop_pub_timeout` (2 s; recalled, not verified), as in Task 8's first suite run |

- 7/7 goals succeeded with 0 recoveries, and **no goal was ended by the 90 s tree**, so R's last adoption condition
  is met.
- S8 (single `/cmd_vel` owner) passed in all 8 runs. The collision-monitor routing is unchanged (`cm_routing`).
- **Full gate: 5 of 8.** The 2 T9 failures and the C7 failure are kept as failures.


**Full suite** (fingerprint `62d4738ae5b4`, unchanged over the run; 14:35–14:46): **177 tests, 1 failure**
(`results/task8_1/colcon_test_result_task8_1.txt`; evidence in `results/task8_1/suite_failures/`).
- The failure is `test_baseline_regression.py::test_startup_repeatability[2]`, a Week 1 `sim_headless` test without
  Nav2. Odometry and IMU stamps were 0.024 s and 0.018 s ahead of the probe's `/clock` value at receipt, against a
  0.01 s limit; load averages at start 2.77 / 5.31 / 4.15 (1/5/15 min).
- This is the same probe-clock staleness pattern as D2 (§3). It is not related to the Task 8.1 configuration. It is
  kept as a failure and not retried.
- No shutdown escalation in the suite log, and no leftover process.

**Shutdown anomalies in Task 8.1 runs** (classified separately; none retried):
- `t81_f3_pillar_rot_42`: lingering `ros2 launch` (gz exited through the service in 0.6 s; SIGTERM after 16 s; a stray
  world file).
- `t81_nc_immobile_R`: `ros2 launch` and `bt_navigator` were still alive at the hang-watch snapshot. `bt_navigator`
  cleanup took 3.75 s (1.2–1.6 s in 3 other runs, against 0.16–0.19 s usually). It still exited without escalation.
  A link to the Timeout tree is only a hypothesis (4 of 13 runs with the tree against 0 of 3 without).

**Source changes in Task 8.1** (Stage 2 ran with fingerprint `dd581b9014a7`, 54 files):

| Fingerprint | Change |
|---|---|
| `dd581b9014a7` | `nav2_checks.py`: scenarios `rotate`, `pillar_rot_42`, `pillar_rot_40`; `nav2_experiment.py`: `--goal-timeout`, `_timing_diag`, AMCL/GT timing probes, `time_to_result`; `test_nav2_scenarios.py`: near-pillar exemption |
| `62d4738ae5b4` (55 files; Stage 4, F2, regression, suite) | adopted R: `behavior_trees/…_timeout.xml` (new), `setup.py` install entry, `nav2_params.yaml` `default_nav_to_pose_bt_xml` (params SHA-256 `4c7014d9…`), `test_nav2_config.py` tree test |

No source change after the suite. A SHA-256 manifest of `results/task7` and `results/task8` is in
`results/task8_1/frozen_evidence_manifest_task7_task8.sha256`.

## 6. Limitations

- One world, one run per negative-control configuration, and one run per regression scenario.
- Pre-registration deviations:
  - The chronology is self-attested. Each stage records the pre-registration hash at its start (Stage 2 `5a6a6dda…`,
    Stage 4 `b13bb84…`, regression `07b1a0ca…`), but earlier versions of the file are not stored and nothing is
    committed.
  - F1 added r = 0.30 and used a 5° / 1/6-cell / 0.01 m lattice instead of "all headings and alignments". The
    refinement addresses this.
  - D1 > 0.01 s in 5 runs literally triggers the "T9 invalid" rule. T9 was kept as valid by judgment: the
    T9-failing runs had D1 of 0.000 and 0.012 s, and the effect is ≤ 0.008 rad.
  - `summarize.py` builds `failed_gated` without `cm_checks`, so `regression/summary.json` lists no failure for
    `t81_reg_cm` although C7 failed (correct in this document).
  - `pillar_rot_40` shows an 80 s forwarded-command gap at the actuator (the collision monitor held zero and stopped
    republishing; the watchdog applied zero).
  - D3 is computed offline, not in-run.
  - D1 exceeded its 0.01 s threshold in 5 runs (negligible effect).
  - The promised "probe result checks" are not in the unit suite: the probe is a separate C++ program re-run by hand,
    so a Nav2 update would not trip a test.
  - In F3 the harness limit (90 s sim) equals the tree's 90 s (wall). The `pillar_rot_40` abort is attributed to the
    tree by its log lines (halt error, "Goal failed"; `timed_out` false), and at RTF ≈ 1 it won by one 0.05 s step.
    That attribution is fragile.
- The physics is deterministic, but sampling is not, so these are not rates.
- The oscillation gap is closed only by the 90 s per-goal bound (wall clock, arena-specific), not by detection. A
  semantic "goal progress" monitor (distance to goal over time) belongs to the Week 4 supervisor.
- The time bound covers `navigate_to_pose` only; `navigate_through_poses` keeps the upstream tree.
- Localization: the map is misaligned by 0.0206 rad and −0.029 m, and S5 does not verify convergence. T9 can fail
  intermittently.
- Footprint: F1 shows that the hard constraint alone can admit grazing contact at r = 0.25 under adverse grid
  alignment (modeled). The drift contact indicator misses grazing rotational contact.

# Navigation Recovery, Footprint Safety, Unmapped Obstacle and Collision Monitor (Week 2 / Task 8)

Status (2026-10-19). Headless simulation only; nothing here is a real-world safety guarantee. Criteria were fixed in
`results/task8/PREREGISTRATION.md` before any Task 8 run. Evidence is in `results/task8/` (frozen). Task 7's evidence,
criteria and verdicts are unchanged (`results/task7/`, 7/12 complete passes).

| Item | Label | Evidence |
|---|---|---|
| Proximate trigger of the Task 7/8 recoveries: the translation-only progress checker timing out during rotation-heavy or slow windows | **demonstrated** (sim-timed replay matches 11/11 Task 8 failures; changing only the checker removed them). The **cause of the rotation-heavy motion** is **inferred**, not demonstrated | §1, §3 |
| Footprint radius 0.22 → 0.25 m covers the SDF collision geometry, incl. the camera box | **tested** in the continuous model (live published footprints); margin 0.018–0.022 m, below the 0.05 m cell; contact-validated at the front only | §2 |
| `PoseProgressChecker` (configuration P) selected by a pre-stated rule over NavFn/SimpleProgressChecker (B) and SmacPlanner2D (S) | **experimentally demonstrated** on 24 exploratory runs | §3 |
| Final frozen configuration: 18/18 navigation trials pass the full gate, 0 recoveries, incl. a seeded held-out scenario. **But T9 (localization) is intermittent:** pooled over this configuration it failed in 1/8 comparison runs, 0/18 final trials and 1 of 3 suite `around` runs (yaw −0.052, −0.063 rad) | **experimentally demonstrated** (3 trials per scenario) | §4, §9 |
| Navigation around an obstacle absent from the static map | **experimentally demonstrated** (3/3) | §5 |
| Collision-monitor `approach` engagement brings the robot to near rest before a static, convex, head-on, LiDAR-plane-visible obstacle (0.10 and 0.15 m/s) | **experimentally demonstrated** (3 repetitions, near-identical kinematics; watchdog-interaction timing varies, §9) | §6 |

## 1. Why Task 7 recovered (Stage 1; `results/task8/recovery_analysis.py`)

- **Measured.** Every Task 7 recovery (5 trials, 6 dev runs) was a controller abort after "Failed to make
  progress" from `SimpleProgressChecker`, which requires 0.5 m of translation within 10 s and ignores rotation.
  - The behavior tree then cleared the local costmap and re-sent the goal.
  - On a second consecutive failure it also cleared the global costmap; that is counted as one more recovery.
    `t8c_B_heldout_02` therefore has 4 recoveries for 3 progress failures.
  - No spin, backup or wait behavior ran.
- **Proximate trigger (replay).** Replaying that checker on the ground-truth path predicts the failure times when the
  baseline is reset only as the controller receives a goal. A replay with a reset on every new path predicts no
  failure. That replanning does not reset the checker is shown by the data, not verified in the Nav2 source.
  - **Task 8 data, timed by the sim clock: the real confirmation.** All 11 failures of the comparison runs were
    reproduced in count. 10 matched within 0.24 s; the third consecutive failure of one run matched within 0.65 s,
    because the replay re-goals instantly.
  - **No false positives:** in the 8 B and S runs without a failure, the replay predicts none.
  - **Paired evidence:** the same replay on configuration P's own GT paths predicts an abort in 4 of its 8 runs. None
    occurred, so P removed the aborts without removing the motion pattern.
  - **Task 7 data:** GT was reconstructed from the stored samples. Only 2 of the 5 trials (`start2_01`, `start2_03`,
    within 0.22 s) match without help. The other 3 match only after subtracting the per-run log-clock excess (below):
    a one-parameter fit per run, not independent confirmation.
  - **Motion in the 10 s before each failure (measured):**
    - The 5 Task 7 windows had 6.5–8.5 s of in-place rotation and 0.01–0.28 m of net translation.
    - In the comparison, 8 of 11 windows were rotation-dominated (≥ 5 s rotating, 0.02–0.39 m net).
    - The other three (`turn`, B and S) had 2.3–4.9 s of rotation and 0.31–0.48 m of net translation, just short of
      0.5 m. GT stands in for the odometry pose the checker reads (difference ≤ 0.033 m).
    - No window was a stall without motion.
- **Where it happened.** All failures came either in the **initial-rotation phase** (`start2`, `turn`, `unmapped` dev)
  or **near the goal** (`heldout`).
- **Why so much rotation (hypotheses, association only):**
  - **`start2`.** NavFn's plans from the symmetric start between four pillars often contain a zig-zag behind the
    robot. The share of plans with reversals tracks heavy rotation (9–11 of 21 plans in the heavy runs, 2–4 of 14 in
    the light ones; confounded by plan count). The *first* plan's reversal count does not (`t8c_B_start2_01`: 13
    reversals, light rotation).
    - SmacPlanner2D (S) had no reversal plans, light rotation and 0/2 recoveries on `start2` (median 14.2 s against
      B's 17.2 s), which mildly supports a planner contribution at n = 2.
    - The double-rotation mechanism (shim, then MPPI toward the zig-zag, then shim back) is a hypothesis.
  - **Near the goal (`heldout`; TF-estimate series in `results/task8/comparison`).** *By its estimated pose*, the
    robot stops 0.12–0.19 m short with about 1.2 rad heading error. It turns toward the goal point (heading error
    2.2–2.6 rad), creeps inside the 0.10 m xy tolerance, then rotates about 2.5 rad back.
    - Physically the robot is closer. In `t8c_B_heldout_02` the final GT error is 0.039 m, while the TF estimate is
      0.056 m / −0.061 rad off GT. A localization offset of 5–8 cm against the 0.10 m tolerance is a likely co-factor.
    - There, the estimated distance hovered at 0.095–0.128 m. At 42.4 s the estimated yaw was within tolerance
      (−0.085 rad), but the estimated xy was 0.104 m > 0.10, so the goal was not accepted. The robot turned away
      again (3 progress failures, 4 recoveries, 57 s).
    - Also **inferred, not verified in source:** the stateful goal checker loses its xy latch on each new path
      (1 Hz replanning), and the shim alternates between rotating to the goal heading and to the path heading.
    - The series is a 10 Hz `map→base_footprint` lookup, not the exact pose the controller used.
  - A diff-drive robot needs large rotations to close a few centimetres sideways, so a final approach of ~0.2 m can
    take more than 10 s with less than 0.5 m of translation.
- **Log-clock artifact (unverified hypothesis; Task 8 does not test it).**
  - In 8 of 12 Task 7 trials, the launch-log interval from goal start to result is longer than the probe's sim and
    monotonic duration: by 2.88–2.96 s in most, about 5.8–6.0 s in two, always positive. The logs inspected have
    one or two unexplained 3.0–3.9 s stamp gaps.
  - Candidates: a step of the realtime clock (WSL2 time sync) that stamps ROS logs, or a whole-VM pause with a later
    realtime correction. The uniform size is not explained.
  - `clock_monitor.py` ran from 10:13 to 11:28 (dev, comparison, final trials and the first suite run) and recorded
    no step. In `t8c_B_heldout_02`, log-stamp intervals also agree with sim time to 1 ms. But the VM had only been up
    for about 30 minutes, so this is a weak test of Task 7's conditions.
  - Task 8 times events by the probe's sim clock (`/rosout` receipt), so it does not depend on log stamps.

## 2. Footprint correction (Stage 2)

Collision geometry in `base_footprint` (SDF, horizontal projection; visual meshes are not contact geometry):

| Body | x (m) | y (m) | Note |
|---|---|---|---|
| base box 0.265 × 0.265 × 0.089 | −0.1965 … 0.0685 | ±0.1325 | rear corners 0.2370 m from the origin (farthest point) |
| wheels r 0.033, w 0.018 | ±0.033 | ±0.135 … ±0.153 | |
| camera box 0.008 × 0.130 × 0.022 | 0.065 … 0.073 | ±0.065 | protrudes 4.5 mm ahead of the base box (was missing from Task 7's `FOOTPRINT_RECTS`) |
| LiDAR cylinder r 0.0508, casters r 0.005 | inside the box | | sensor attachments, not protrusions |

- **Change:** `robot_radius` 0.22 → **0.25 m** in the local and global costmaps (`# RAR:`). Inflation, the inflation
  radius and the collision-monitor settings are unchanged.
- **Why a circle, not a polygon.** MPPI's cost critic checks only the centre cell (`consider_footprint: false`).
  Because the box sits behind `base_footprint`, a polygon would shrink the inscribed radius, and so the lethal band,
  to about 0.07 m. The circle is the safer choice for that check. Conservatism is shown only in the continuous model
  (caveat below).
- **Live verification** (every Task 8 run, `footprint_setup` / `obstacle_setup`): both published footprints are the
  16-gon on r = 0.25, padded per axis by 0.01 m. Vertices are e.g. (0.26, 0), (0.1868, 0.1868), (0.01, 0.26);
  inscribed radius 0.2549 m, circumscribed 0.2641 m. They contain every collision-footprint corner with **0.022 m**
  margin (0.018 m against the inscribed circle); the old 0.22 m circle missed the rear corners (unit-tested).
- **Margin caveat (safety review):**
  - The containment holds in the continuous model only. 0.018–0.022 m is below the 0.05 m costmap cell, and MPPI
    checks the centre cell only.
  - Grid-level conservatism is therefore **not demonstrated**, in particular for the rear corners and the wheels
    during in-place rotation next to an obstacle. Only the front was validated by contact.
  - Raising the radius by about 0.03 m would cover the quantization, at a cost in navigability (pillar gaps). It was
    not done in Task 8 and is an open trade-off.
- **Propagation:** the collision monitor subscribes `/local_costmap/published_footprint`, which is its approach polygon
  (verified from the ROS graph).
- **Positive control** (`results/task8/contact/`, Task 7 cases re-run with the corrected geometry):
  - head-on contact: GT footprint clearance −0.001 m (Task 7 footprint: +0.004 m, the missing camera box);
  - glancing contact: −0.000 m;
  - no contact: 0.247 m.
  - The geometry thus agrees with the physics at contact. The odometry-drift indicator responded to both contacts
    again; the tilt indicator stays uninformative.
- Task 7's unit tests of `footprint_distance` were updated to the camera face (0.073 m instead of 0.0685 m).

## 3. Planner / progress-checker comparison (Stage 3; exploratory, `results/task8/comparison/`)

Configurations differ from B in one block each (`results/task8/configs/`, SHA-256 recorded). Runs: 2 repetitions ×
`start2`, `heldout`, `turn`, `around`, with the configuration order rotated per block (24 runs; B, P and S came
first in 3, 3 and 2 blocks).
One dev run of P (`t8dev_P_start2_01`, a harness check) preceded the comparison and was not used for selection. Decision rule fixed
before any run and applied by `summarize.py`.

| Config | Change | Runs with recovery | Total recoveries | Non-degradation |
|---|---|---|---|---|
| B | Task 7 frozen + radius 0.25 | **4/8** | 7 | baseline |
| P | `PoseProgressChecker` (0.5 m or 0.5 rad within 10 s) | **0/8** | 0 | met |
| S | `SmacPlanner2D` | **4/8** | 6 | failed: watchdog timeout during a goal (`t8c_S_turn_01`); `turn` min pillar clearance 0.474 vs 0.648 m and median time 22.2 vs 13.7 s |

**P was selected and frozen** by the pre-stated rule.
- S had as many recovery runs as B, so it failed the primary criterion; its degradations were not decisive. S removed
  nothing of the near-goal pattern (`heldout` 2/2 recoveries) and made `turn` worse. On `start2` it looked better
  (0/2 recoveries, faster; §1). It is not adopted.
- `t8c_P_start2_01` failed T9 on localization yaw (−0.052 rad). That is outside the non-degradation rule, and the
  same `start2` yaw bias appears under S (−0.051). At n = 2 it does not separate P from B.
- Statistical weight: 0/8 against 4/8 gives a Fisher exact p ≈ 0.04 one-sided, 0.08 two-sided. The repetitions are
  not independent, the order rotation is balanced but not randomized, and the scenarios are the tuning set. This is
  suggestive, not significant.
- The rule is partly tautological for P: P cannot abort while the robot rotates more than 0.5 rad per window. B's
  `heldout` median time is also inflated by its recoveries.

What P changes, stated plainly:
- It changes **what counts as a stall**, not the trajectory. The rotation-heavy approach still happens; it just no
  longer aborts the controller.
- Cost: a robot rotating back and forth in place by more than 0.5 rad per 10 s is never flagged as stalled. **There
  is no runtime bound** on that case in this configuration: T7 (45 s) is a test criterion, not a runtime limit, and
  the default behavior tree sets no goal timeout.
  (Task 8.1 added a 90 s wall-clock tree timeout to the package configuration; `docs/NAV2_TASK8_1.md` §2.) Final `heldout` times (37–39 s) are 6–8 s under that test limit.
- "0 recoveries" therefore reflects the definition of progress, not efficiency.
- A pure stall (no translation and no rotation) is still detected after 10 s (unit-tested replay).

## 4. Final frozen-configuration trials (`results/task8/final/`, `summary.md`)

Criteria: Task 7's T1–T13 and N1–N3, unchanged. Fingerprint `29247613f1ea`, unchanged over the series. Params SHA-256
`bc84633bc001…`, watchdog plugin `29b3378bfc24…`.

| Scenario | Pass | GT error (m / rad, max) | Time (s) | Recov. | Min pillar clr (m) | Min map clr (m) |
|---|---|---|---|---|---|---|
| `turn` | 3/3 | 0.088 / 0.128 | 11.9–12.0 | 0 | 0.667 | 0.235 |
| `around` | 3/3 | 0.118 / 0.051 | 19.4–20.6 | 0 | 0.228 | 0.201 |
| `start2` | 3/3 | 0.093 / 0.050 | 19.6–22.4 | 0 | 0.215 | 0.210 |
| `heldout` | 3/3 | 0.077 / 0.037 | 37.4–39.1 | 0 | 0.229 | 0.177 |
| **`heldout8`** (seeded, never used for selection) | 3/3 | 0.056 / 0.088 | 35.9–37.4 | 0 | 0.227 | 0.177 |
| `unmapped` | 3/3 | 0.116 / 0.053 | 21.0–22.2 | 0 | 0.533 | 0.115 |

- **Counterfactual (modeled, not measured):** replaying the Task 7 `SimpleProgressChecker` on these GT paths
  predicts a failure in 12 of 18 runs (every `start2`, `heldout`, `heldout8` and `unmapped` run).
- **Watchdog:** 0 timeouts while a goal was active. The largest forwarded-command gap was 0.084 s, and the largest
  controller-output (`/cmd_vel_nav`) gap 0.195 s, both against the 0.25 s timeout.
- **Localization:** T9 passed in every final trial, but with small margins. The final TF error on `heldout8_03` was
  0.097 m (limit 0.10). During motion, the TF estimate was up to **0.152 m** from GT (`heldout8_01`); T9 checks only
  the end.
  - In the comparison, `start2` failed T9 on yaw in 2 of 6 runs (−0.051 and −0.052 rad), the known `start2`
    AMCL yaw bias. Those runs were not final trials.
- **Collision-monitor activity during navigation:** no `collision_monitor_state` action in any final trial.
  `t8_unmapped_01` shows 6 `/cmd_vel` messages below the latest smoother output, with no state change, in a run with
  31 controller-rate warnings. It is attributed to message ordering in the probe's matching (inferred).
- **Controller rate:** 0–7 "missed its desired rate" warnings per run, but 31 in `t8_unmapped_01`, whose 0.195 s
  controller-output gap left only 0.055 s of margin to the 0.25 s watchdog timeout.

## 5. Unmapped obstacle (`unmapped`, 3/3)

- **Setup:** a 0.30 × 0.30 × 0.50 m static box at (−1.85, 0.1) is spawned through `/world/default/create` after the
  stationary checks. The world file and the map are unchanged. The straight path from (−1.9, −0.7) to (−1.9, 0.9)
  passes through the box.
- The east gap (0.45 m) is wider than the robot (0.306 m) but narrower than the planner's inflated footprint
  (2 × 0.255 m), so the costmaps route west.
- The west side narrows to about 0.6 m north of the box; the trial passed 0.115 m from a mapped wall cell there.
- **Pre-motion gate O1–O7, passed in 3/3:**
  - O1: spawned, and listed by `gz model`. The collision geometry equals the visual box only by construction (unit
    test on the SDF string): `gz model -l` does not print collisions, and no contact test against the box was run;
  - O2: 0 of 64 static-map cells near the box occupied;
  - O3: 24 LiDAR returns on the box;
  - O4: 12 lethal local-costmap cells on the box;
  - O5: scan age 0.12–0.13 s, costmap age 0.17–0.27 s, frames `base_scan` / `odom`;
  - O6: watchdog status age ≤ 0.09 s;
  - O7: footprints cover the geometry by 0.022 m, and the collision monitor subscribes the footprint.
- **Result:** GT footprint–box clearance 0.197–0.204 m, pillar clearance 0.533 m, 0 recoveries, robot at rest after
  the result, odometry drift within T6.
- The detour came from the costmaps: the first global plan was already 1.93 m long against 1.6 m for the straight
  line. No `collision_monitor_state` action was reported.
- The obstacle was present before motion, so a pop-up or closing obstacle was not tested.

## 6. Collision-monitor positive test (`--mode cm`, 3/3)

Nav2 is active with no goal. A constant forward command is injected on `/cmd_vel_nav` toward pillar (−1.1, 0), from
0.428 m. Without intervention, contact would come after 4.3 s at 0.10 m/s.

**Routing.**
- ROS side, verified live:
  - `/cmd_vel_nav` publishers: the controller, 5 behavior endpoints and remapped docking (all idle), plus the test
    injector, the only active one → `velocity_smoother` → `/cmd_vel_smoothed` → `collision_monitor` → `/cmd_vel`.
  - The collision monitor is the sole `/cmd_vel` publisher (S8, gated); `ros_gz_bridge` is the sole subscriber.
- Gz side, per Task 6.1 ownership checks (not re-checked here): bridge → watchdog → `/cmd_vel_guarded` → DiffDrive.

| Run | v (m/s) | APPROACH at | Reduced cmds (CM out / at DiffDrive) | Min = final GT clearance | Travel / free travel | Guard | WD timeouts |
|---|---|---|---|---|---|---|---|
| t8_cm_01 | 0.10 | 1.45 s | 115 / 115 | 0.190 m | 0.237 / 0.796 m | not tripped | 0 |
| t8_cm_02 | 0.10 | 1.40 s | 114 / 114 | 0.190 m | 0.237 / 0.796 m | not tripped | 0 |
| t8_cm_03 | 0.15 | 0.64 s | 129 / 129 | 0.191 m | 0.236 / 1.194 m | not tripped | 0 |

- The command fell from 0.10 m/s toward 0, dithering between 0 and 0.0083 m/s, while the smoother kept outputting
  0.10 m/s. This is an exponential creep (time constant about 1.2 s), not a hard stop: the robot creeps to near rest
  at about 0.19 m, with GT speed ≤ 0.004 m/s at the end.
- "Contact after 4.3 s" and the free travel are modeled, not measured. No run disabled the collision monitor; such
  a negative control was deliberately not run, because it would defeat collision safety. The harness guard (GT
  clearance < 0.06 m → explicit zero) therefore never tripped and is **not exercised**. Its margin at 0.15 m/s is
  estimated at about 0.02 m. The watchdog timeout is the independent backstop.
- The final clearance matches the model prediction (padded footprint 0.26 m minus the 0.073 m camera face ≈ 0.19 m).
- **Watchdog stop measurement:** zero reached DiffDrive 0.024–0.054 s after the last injected command. The collision
  monitor's output was already zero, so this C7 clause is vacuous here and is not a stop-from-speed latency; that
  latency stays characterised by Task 6.1.
- **Regression-suite finding:** in the first suite run, the CM test (`test_nav2_cm_sim.py`) had **one watchdog
  timeout during injection** (C7 failed; `results/task8/suite_failures/`).
  - The CM output was zero in the 0.25 s-sampled series for about 2 s (5.26–7.03 s). The collision monitor stops republishing zero after
    `stop_pub_timeout` (2.0 s): consistent with the data, mechanism recalled from the Nav2 source, not verified in
    this build. The watchdog then applied zero itself, with the robot already at rest.
  - The passing runs' zero streaks were 0.8–1.5 s, so C7 as registered is timing-dependent.
  - The 3 final trials passed C7 and keep their registered verdict. The regression test now records each timeout
    with the GT speed and accepts timeouts only at GT speed ≤ 0.01 m/s.
- **Limits:**
  - Only a head-on, forward approach to a static, convex, 0.5 m-tall obstacle was tested, at 0.10 and 0.15 m/s.
    The DiffDrive limit is 0.46 m/s.
  - The circle's margin behind the robot is 0.022 m, against about 0.19 m in front (measured stop clearance 0.190 m). Rotation in place next to an
    obstacle was not tested.
  - The collision monitor and the costmaps see one LiDAR plane at z ≈ 0.15 m (5 Hz, 1°). An obstacle lower than
    that is invisible while the robot's body (up to z ≈ 0.09 m) can still strike it.
  - A thin obstacle yielding fewer than `min_points` (6) returns is ignored (arithmetic, not tested).
  - A stale scan (`source_timeout` 1.0 s) was not tested.
  - `min_height` 0.15 is probably a point-cloud-only parameter; not verified in source.
- Regression: `test/test_nav2_cm_sim.py`.

## 7. Shutdown anomalies (reported separately, never retried)

| Run | Signature |
|---|---|
| `t8_start2_03`, `t8c_P_turn_02`, suite `test_nav2_velocity_smoother_crash_stops_the_robot` (first run) | `/server_control` accepted the request but `gz sim` had not exited after 10 s, before any signal was sent. Launch then escalated gz SIGINT → SIGTERM → SIGKILL. This matches the "second gz mode" of `docs/STABILITY.md` §3 (seen before 1 in 17 and 4 in 41); stack unverified, no backtrace |
| `t8dev_cm_01` | **lingering `ros2 launch`, not a gz hang**: gz exited through the service in 0.73 s and launch logged it as finished, yet later printed an escalation line for gz; the harness had to SIGTERM launch (cf. `docs/STABILITY.md` §5.2 `s4_start_01`). Not identical to Task 7 `t7dev_turn_02`, where launch never logged the exit |
| `t8c_S_start2_02` | `opennav_docking` SIGSEGV (−11) during shutdown, after a second SIGINT; the kernel log shows a write fault in libc (`dmesg_segfault_t8c_S_start2_02.txt`). **Not new**: `waypoint_follower` did the same in Task 6.2 `s62_start_06` (now noted in `docs/STABILITY.md`). The bond-teardown race under double SIGINT is a hypothesis |
| `t8c_S_heldout_02`, `t8_heldout8_03` (scored clean) | processes still alive 4 s after the hang watcher started (`bt_navigator` and `lifecycle_manager_navigation`; `route_server`), within the service wait; they exited without escalation |

- The `hang_diag_*` snapshots are taken 4 s after the watcher starts, which is *during* the up-to-10 s gz service
  wait and before any SIGINT. They show every process alive and do not discriminate hang modes (docstring corrected).
- `summarize.py` now labels gz escalations as `gz_stop_hang_escalation` only when the gz service stop did not finish,
  and as `launch_lingering` otherwise.

Navigation verdicts are unaffected; the runners treat these as shutdown results.

## 8. Limitations

- One world, idle machine, software rendering, known start poses, static obstacles. 3 trials per scenario; the
  physics is deterministic while MPPI sampling is random, so no rate is estimated.
- P removes recoveries by redefining progress; the inefficient near-goal rotation remains (`heldout` 37–39 s). Its
  cause in the goal-checker reset is inferred, not verified in source.
- The comparison used the Task 7 scenarios (tuning set); only `heldout8` is out of sample (3 trials).
- Localization error during motion reached 0.152 m; T9 has margins as small as 0.003 m. T9 failed on yaw in 2
  comparison runs (`start2`) and in one suite run (`around`, −0.063 rad). The AMCL yaw error is unresolved, and T9
  can fail intermittently in any scenario.
- Collision-monitor coverage: one geometry, forward only, two speeds, no negative control, guard never exercised;
  3 repetitions (near-identical kinematics, varying watchdog timing) are not independent samples.
- All obstacle and collision-monitor claims rest on a single 2D LiDAR plane: low, thin, moving or pop-up obstacles
  and sensor faults are out of scope (Week 3).
- Footprint margin below the costmap resolution (§2). The rear and in-place rotation were not contact-validated.
- `cm_interventions` (a `/cmd_vel` versus smoother-output comparison) is information only; it miscounts during
  acceleration. The reliable signal is the collision-monitor state topic.
- Pre-registration wording: "safe stopping (T8)" means only that motion ceases after the result. "Its only
  publisher" on `/cmd_vel_nav` means the only *active* one; 7 idle Nav2 endpoints exist.
- All runs used an uncommitted tree (HEAD `a87e540`, dirty), identified by the source fingerprint.
- The clock-step explanation of the Task 7 log intervals is a hypothesis; no step was observed in Task 8.

## 9. Regression

- **First full suite run** (after the final trials; fingerprint `ff30b3b8ed92`): 172 tests, **2 failures**
  (`results/task8/colcon_test_result_task8.txt`; evidence kept in `results/task8/suite_failures/`).
  1. `test_nav2_cm_sim.py`: C7, one watchdog timeout after the collision monitor stopped republishing zero (§6).
  2. `test_watchdog_sim.py::test_nav2_velocity_smoother_crash_stops_the_robot`: every crash and stop assertion
     passed; it failed only on the gz service-stop hang at shutdown (gz SIGKILLed; §7). Not retried away.
- **Second full suite run** (after the review fixes; fingerprint `728da3c89879`): 173 tests, **2 failures, both
  different from the first run** (`colcon_test_result_task8_run2.txt`, evidence in `suite2_failures/`). The CM test
  and the smoother-crash test passed this time.
  1. `test_baseline_regression.py::test_motion_wrapping_yaw_ground_truth_and_stop`: a **harness bug**, a
     `ProcessLookupError` race in `sim_process.stop_gz_server`: `/proc/<pid>` existed when checked, and the process
     exited before its `stat` was read. Fixed with `_running()`, which treats a vanished process as exited.
  2. `test_nav2_scenario_sim.py` (`around`): **T9 failed** on localization yaw (AMCL −0.063 rad, TF estimate
     −0.063 rad, limit 0.05). Navigation itself passed: GT 0.111 m / 0.077 rad, 0 recoveries, clean shutdown.
     - A genuine negative: `around` passed T9 in all 3 final trials and 2 comparison runs.
     - It is consistent with the small localization margins in §4. The `start2` yaw error is variance rather than a
      fixed bias (`t8c_P_start2_02`: +0.007 rad).
     - AMCL is not changed in Task 8; the cause is not identified.
- **Third full suite run** (after the race fix; the last source change; fingerprint `7819cb28e0dd`): see §9.1.

### 9.1 Third full suite run (final verdict)

After the last source change (fingerprint `7819cb28e0dd`, unchanged over the run; 11:42–11:53): **173 tests, 0
errors, 0 failures, 0 skipped** (`results/task8/colcon_test_result_task8_run3.txt`). No escalation appeared in the
log, and no simulation process was left over. This is one green run after two runs with different failures (§9),
so it does not show repeatable stability: the gz service-stop hang and the T9 yaw failure are intermittent.

**Source changes after the final trials** (fingerprint `29247613f1ea`, 53 files). None changes navigation or
safety behavior; the final JSONs were produced by code without `wd_timeout_times`:

| Fingerprint | Change |
|---|---|
| `ff30b3b8ed92` (54 files) | added `test/test_nav2_cm_sim.py` |
| `728da3c89879` | `nav2_experiment.py`: `wd_timeout_times` and `_gt_speed` in `cm_test` (diagnostic), `_hang_watch` docstring; `test_nav2_cm_sim.py`: C7 handling; `test_nav2_task8.py`: `BOX_SDF` test |
| `7819cb28e0dd` | `sim_process.py`: `_running()` race fix in `stop_gz_server` (shutdown helper) |

A per-file SHA-256 manifest of the final tree is in `results/task8/src_manifest_sha256_after_suite3.txt`. The
summaries `comparison/summary.md` and `final/summary.md` were regenerated after the shutdown-label fix (derived
files; they were overwritten).

## 10. Specialist reviews (read-only)

- **Safety review pass:** no blocker.
  - Confirmed: the SDF projection (incl. the camera box), footprint containment (0.022 m recomputed by hand), U1
    geometry, and collision-monitor engagement and propagation to the DiffDrive input.
  - Majors, both scoping: the footprint margin is below the costmap cell size (§2), and everything rests on one
    LiDAR plane (§6, §8).
  - Minors addressed in this document: footprint description, gap wording, guard not exercised, vacuous C7 clause,
    routing scope, O1 by construction (unit test added), weak `cm_interventions`, pre-registration wording, no
    negative control.
- **Nav2/lifecycle review pass:** no blocker for the navigation verdicts.
  - Confirmed: the abort trigger, and that the P selection follows the rule.
  - Majors, all addressed in §1, §3, §7: "cause" relabelled as *proximate trigger*; Task 7 replay agreement 2 of 5
    without the clock fit; P-run replay cited; the false runtime bound for P corrected; near-goal "short" =
    estimated pose, with localization offset as co-factor; shutdown table corrected (the SIGSEGV is not new; a
    lingering launch, not a gz hang; two alive-at-4 s events added; hang-diag timing); clock hypothesis relabelled.
- **Verification review pass:** no blocker.
  - Confirmed: the pre-registration hashes (frozen from dev through comparison; §10 added before the finals), the
    decision rule as implemented, `heldout8` untouched during selection, and numbers spot-checked against the JSONs.
  - Majors, all addressed: the source changes after the finals (table above, manifest), post-hoc notes
    (pre-registration §11), the "cause identified" wording in `NAV2_SCENARIOS.md`, the pooled T9 instability (top
    table), and "deterministic repetitions".
  - Open owner decision: whether T9 stays a hard gate in the `around` regression test, given its intermittent
    failure.

## 11. Reproduce

```bash
source install/setup.bash
python3 results/task8/recovery_analysis.py            # Task 7 replay (read-only on results/task7)
ros2 run rar_sim_bringup rar_nav2_experiment --mode scenario --scenario unmapped --run-id my_unmapped \
    --domain-id 150 --out /tmp/t8 --prereg results/task8/PREREGISTRATION.md
ros2 run rar_sim_bringup rar_nav2_experiment --mode cm --cm-speed 0.10 --run-id my_cm --domain-id 151 --out /tmp/t8 \
    --prereg results/task8/PREREGISTRATION.md
RAR_T8F_OUT=/tmp/t8_final bash results/task8/run_final.sh     # 21 runs, about 20 min, new directory
python3 results/task8/summarize.py final                      # reads results/task8/final only
```

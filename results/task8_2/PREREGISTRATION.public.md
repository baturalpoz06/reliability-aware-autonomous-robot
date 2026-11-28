> **Publication-safe copy of results/task8_2/PREREGISTRATION.md (prepared for publication, 2026-11-28). Names of local development tools and review roles were replaced by neutral descriptions, local paths were shortened and lines about local development-tool files were omitted; scientific content, data and decisions are unchanged. Original SHA-256 22d98b2366f99c18026c18dbe0b3d84c7fbc5de8c7da21ccd278c8356f1929ce, kept in the local evidence archive.**

# Task 8.2 pre-registration: localization frames, timestamp validity, footprint closure, timeout stop, regression

Written 2026-10-20 13:20 (+03), **before any Task 8.2 simulation run and before any source or configuration change**.
Simulation only; nothing here is a real-world safety guarantee. Every Task 8.2 run uses a new ID prefix `t82_` and writes
only below `results/task8_2/`. Task 7, Task 8 and Task 8.1 criteria, results and verdicts are **not re-scored**: their
failures stay failures (§7 lists them). New outcomes are reported next to them, never in place of them.

Source at writing: Git HEAD `a87e5403…`, working-tree fingerprint `62d4738ae5b4` (55 files, identical to the Task 8.1
final source). Evidence freeze: `stage1/` (git status and tracked diff, SHA-256 of all 440 files in `results/task7`,
`results/task8`, `results/task8_1`, the source manifest, and `historical_d1_classification.txt`).

## 1. Frame semantics (to be verified live and recorded in every new Nav2 run)

| Quantity | Frame (expected) | How verified |
|---|---|---|
| Gazebo ground truth | `world`; pose of model `turtlebot3_waffle`, whose origin is `base_footprint` (SDF: link at the model origin) | SDF; recorder takes the model entry of `/world/default/dynamic_pose/info` |
| `/amcl_pose` | `header.frame_id == 'map'`, stamp = scan stamp | recorded per run |
| `/map` | `map`; origin (−10, −10), orientation identity, 384 × 384, 0.05 m | S3 (unchanged) plus the origin quaternion, recorded |
| TF | `map → odom` (AMCL), `odom → base_footprint` (DiffDrive via bridge), unique parents | S6 (unchanged) |
| Occupancy origin | pose of the lower-left corner of the lower-left cell in `map` (map_server); AMCL's `map_t` stores only `origin_x/origin_y` (`nav2_amcl/map/map.hpp`), so a yaw in the map YAML would be ignored by AMCL | header inspection (done) |
| `odom` | starts at the spawn pose in `world` (Task 4) | unchanged |

**Hypothesis to validate:** `map` ≠ `world`. They differ by a rigid transform `T_wm` (map → world), primary estimate
from the 9 surveyed pillars (Task 8.1, deterministic from the pinned map `tb3_sandbox.pgm`):
θ = +0.020595 rad, t = (−0.028821, +0.000106) m, `p_world = R(θ) p_map + t`.

### 1.1 Independent validation of `T_wm` (V1, gate for using it)

- Dedicated capture (`frames/`): `sim_headless` (no Nav2), robot at rest at 4 spawn poses (−2.0, −0.5, 0),
  (0.55, 0.55, −π/2), (0.2, −1.75, 0.26), (−0.55, −0.55, π/2); 10 LiDAR scans per pose with the GT pose.
- Scan points are placed in `world` from the GT pose and the scanner offset (−0.064 m); a point-to-point ICP
  (nearest occupied map cell centre, pairs > 0.15 m rejected, initial guess identity) estimates `T_wm` per pose.
- **Pass:** median |θ_V1 − θ_fit| ≤ 0.005 rad and every pose ≤ 0.008 rad; at each scan position the two transforms
  displace the point by ≤ 0.03 m from each other.
- V2 (informational): in the new Nav2 runs, the AMCL world-frame error vector with and without `T_wm`.

### 1.2 Decision rule A/B (stated before V1)

- B (a corrected map with a yaw origin) is **not viable as a YAML change**, since AMCL ignores the origin yaw. B would
  need a resampled image: a new asset with ±½-cell resampling error, and it would change every frame-dependent result.
- **If V1 passes → A:** a versioned, validated frame transform in the harness. The pinned map is unchanged.
  - World-defined scenario poses are converted into `map` for Nav2's inputs (AMCL prior and goals).
  - Nav2 estimates are converted into `world` for comparison with GT.
  - Map-cell clearances (T5, O2) are evaluated with GT poses expressed in `map`.
  - The identity convention (Task 7–8.1) stays selectable for reproduction.
- **If V1 fails → no correction** is applied. T9 is evaluated in the identity convention only, and the result is escalated.

### 1.3 Localization criterion T9w (thresholds unchanged: ≤ 0.10 m and ≤ 0.05 rad)

- **T9w** = both the AMCL pose and the TF `map → base_footprint` estimate, mapped to `world` by `T_wm`, versus GT at
  the estimate's own stamp (§1.4).
- Wrapping: `angle_diff`.
- Legacy T9 (identity, nearest-before GT) is still computed and reported as **informational**. It is not the gate,
  because it compares two frames.
- S5w (informational): the initial AMCL estimate in `world` versus the GT spawn pose.

### 1.4 Timestamp procedure M2 (new measurements only)

- GT is **linearly interpolated** at the estimate stamp between the bracketing GT samples (yaw by `angle_diff`).
- Valid only if both brackets exist and their spacing ≤ 0.040 s (nominal GT period about 0.017 s). Otherwise T9w is
  **invalid** (reported, not passed).
- The TF estimate is compared at its transform stamp the same way.
- The historical D1 quantity (AMCL stamp − last GT sample at or before it) is still reported against the original
  0.010 s for every new run.
- **Historical classification is unchanged:** D1 > 0.010 s in 5 of 16 Task 8.1 runs (`t81_reg_around` 0.015,
  `t81_reg_heldout` 0.015, `t81_reg_heldout8` 0.012, `t81_reg_unmapped` 0.015, `t81_f3_pillar_rot_42` 0.015). These stay
  timing-criterion failures.
- **Validation of M2 (pass needed before use):** unit tests:
  - exact on synthetic linear motion;
  - correct across the ±π wrap;
  - rejects gaps > 0.040 s and out-of-range stamps;
  - live: |M2 − held-sample| position difference ≤ v_max × 0.020 s in every new run.

## 2. Footprint (candidate `robot_radius` 0.27 in both costmaps; nothing else changes)

The collision monitor's polygon is the local published footprint (unchanged wiring), so it follows the radius.

| ID | Test | Pass |
|---|---|---|
| F1x | Exact model (Task 8.1 refinement, re-run into `footprint/`): worst admitted clearance over 2,500 grid alignments, all headings (covers front, rear, rear corner), plus per-face variants (front-facing / rear-facing headings ±10°) | ≥ 0.000 m at 0.27 |
| F2x | Live costmap: Nav2 launched at 3 poses near pillars with yaw 0.35 / 1.2 / 0.0 rad (rotated or shifted grids) for r = 0.25 (positive control) and r = 0.27. For each admitted local-costmap cell (OccupancyGrid 0–98, i.e. below inscribed), within 0.70 m of a pillar centre and on the scanner-visible side (angle at the pillar between cell and scanner ≤ acos(R/D) − 5°), worst clearance = distance(pillar centre, cell square) − 0.2370 − 0.15. Costmap `odom` → `world` via the GT spawn pose | 0.27: minimum ≥ 0.000 m. 0.25: reported; if it shows no negative value, F2x is labelled non-discriminating |
| F3x | Physics contact controls (`sim_headless`, direct commands, no Nav2): `front` (+0.1 m/s into pillar (−1.1, 0), front face 0.08 m away), `rear` (Task 8.1 case), `rotate_corner` (Task 8.1 case). New motion indicator: translation cases, GT speed < 50 % of the commanded speed while commanded (after 0.5 s); rotation case, GT centre displacement > 0.010 m during commanded pure rotation | per case: the indicator fires, and the model clearance at indicator onset is within [−0.010, +0.010] m |
| F4x | Navigation with r = 0.27 (config file `configs/C27.yaml`): `around`, `start2`, `heldout` (0.8 m pillar gaps), `pillar_rot_42`, new `pillar_rot_45` (centre 0.45 m from pillar (−1.1, 0), 3.09 rad clockwise turn, sweep clearance 0.063 m) | gap scenarios: T1 SUCCEEDED, T4 ≥ 0.05 m, T6 no contact. Pillar scenarios: no contact (T4 > 0, T6); SUCCEEDED or a refusal are both reported (refusal = liveness limitation) |
| F5x | Consistency: local and global published footprints cover the collision rectangles (margin > 0); collision monitor subscribed; inscribed radius as computed | every run |

**Decision:**
- Adopt 0.27 if F1x, F2x(0.27), F3x and F4x (gap scenarios) all pass.
- If F1x or F2x fails at 0.27, a conservative polygon footprint is investigated and the issue escalated.
- If F4x gap navigation fails, escalate. There is **no silent return to 0.25**, and inflation, obstacle costs, the
  collision monitor and the watchdog are not weakened.
- Even if adopted, +0.007 m modeled is a discretization closure, **not a safety margin**.

## 3. Timeout and physical stop (configuration frozen after §2)

| ID | Trial | Purpose |
|---|---|---|
| TS1 | Test-only tree `bt/…_timeout12s.xml` = the production tree with `msec="12000"` (unit-checked: only that attribute differs), `heldout` goal (≈ 39 s), robot translating at about 0.15 m/s when it fires | BT `Timeout` halt from motion |
| TS2 | Production 90 s tree, `heldout`, harness `--goal-timeout 12` (client `CancelGoal` from motion) | cancellation path from motion |

- **Recorded** (probe sim clock at receipt, actuator and GT at gz stamps):
  - bt_navigator and controller log lines;
  - action status and result receipt;
  - last nonzero and first zero on `/cmd_vel_nav`, `/cmd_vel_smoothed`, `/cmd_vel` and the actuator input;
  - GT speed series.
- **Halt instant** t_h = the earliest of: controller "Cancellation was successful" / "Stopping the robot" receipt, and
  result receipt.
- **Pass (each trial):**
  - the robot was moving at t_h (GT speed ≥ 0.05 m/s);
  - GT speed ≤ 0.01 m/s within **1.0 s** of t_h and held ≥ 1.0 s;
  - travel after t_h ≤ **0.10 m**;
  - no nonzero actuator input after the stop;
  - single `/cmd_vel` owner (S8).
- **Justification of the bound:**
  - controller zero within one 20 Hz cycle (0.05 s);
  - smoother deceleration 0.5 m/s² from 0.15 m/s gives 0.30 s;
  - collision monitor and watchdog are pass-through (ms);
  - plant settle observed ≤ 1.5 s from stale input in W2 (that includes the 0.5 s smoother timeout).
  - Expected stop ≈ 0.4–0.6 s and ≈ 0.03 m.
  - Backstops if no zero arrives: smoother timeout 0.5 s and actuator watchdog 0.25 s.
- **Not tested** (stated in advance): the 90 s production timer firing *while moving*. No goal in this arena keeps the
  robot moving for 90 s while satisfying the progress checker. Its mechanism is identical to TS1 apart from the period.

## 4. Week 1 timing test (`test_startup_repeatability[2]`, Task 8.1 suite)

- **Hypothesis H1 (harness):** `lag = clock_at_receipt − stamp` uses the probe's last *processed* `/clock`. After the
  single-threaded executor stalls, queued `/clock` messages are processed after a later-arriving odom/IMU message, so the
  stamp appears ahead by several 3 ms steps.
- **Alternative H2 (upstream):** the stamp really is ahead of `/clock` at DDS reception (bridge ordering).
- **Test** (`timing/`):
  - Record the DDS `received_timestamp` of every `/clock`, `/odom` and `/imu` message (rclpy message info).
  - Reference clock for a sensor message = the latest `/clock` value whose received timestamp ≤ the sensor message's
    received timestamp.
  - Run 1 (normal) and run 2 (probe stall injected: a 60 ms busy callback every 0.5 s in the probe), both in
    `sim_headless`.
- **H1 supported if:**
  - run 2's legacy `lag_min` < −0.0031 s while the received-order metric is ≥ −0.0031 s for all samples in both runs;
  - and the legacy and received-order metrics agree within one step in run 1.
- **H2 supported if** the received-order metric itself is < −0.0031 s.
- **If H1:** the Week 1 stamp check is computed from the received-order reference, with a unit test reproducing the
  inversion. The legacy value is kept as informational. The Task 8.1 failure stays recorded as a failure of the legacy
  metric.
- **If H2 or inconclusive:** it stays an open intermittent issue.

## 5. Final verification (frozen final source and package configuration; one run each, no hidden retries)

1. Unit tests (`RAR_SKIP_SIM=1`), including the new frame, M2, footprint and timing tests.
2. F1x/F2x results are from §2; the final package configuration must equal `configs/C27.yaml` (if adopted).
3. Controls: `rotate` (legitimate turn) and an immobile negative control (smoother bounds 0) with the final
   configuration. Pass: the progress checker fires (first failure ≤ 15 s), and the goal ends without contact.
4. TS1 and TS2 (§3).
5. Scenarios `turn`, `around`, `start2`, `heldout`, `heldout8`, `unmapped`, `pillar_rot_42`, and `cm`:
   - Task 7 gate T1–T13, with T9 → T9w (§1.3) and T5 evaluated in `map`;
   - U1 for `unmapped`; C1–C7 for `cm`;
   - legacy values reported as informational.
6. Collision-monitor engagement (C1–C3) and watchdog routing (S8, actuator reasons) from these runs.
7. The full `colcon test` suite **twice** on identical source (fingerprint recorded before and after each). Every
   failure is reported, and nothing is retried.

**Shutdown anomalies** (lingering launch, escalation, stray files, slow cleanup) are classified separately from test
verdicts.

## 6. Reviews

- `Nav2 lifecycle review`: frames, time, timeout and stop.
- `Gazebo safety review`: footprint, contact and actuation.
- `verification review`: pre-registration adherence and evidence integrity.

All read-only, after the runs.

## 7. Historical failures (unchanged, listed so that new outcomes are not confused with them)

- **Task 7:** see `results/task7/summary.md` (verdicts unchanged).
- **Task 8:** see `results/task8/` (gate failures as recorded, including T9 failures and C7 in the first suite run).
- **Task 8.1:**
  - T9 failures `t81_reg_start2` (yaw −0.053) and `t81_reg_heldout8` (position 0.123);
  - C7 in `t81_reg_cm`;
  - D1 > 0.010 s in 5/16 runs (§1.4);
  - F2 rear-corner drift criterion not met;
  - full suite 177 tests with 1 failure (`test_startup_repeatability[2]`).

## Amendment 1 — 2026-10-20 13:34:47 (file time of `stage1/PREREGISTRATION_amend1.md`; the heading first said "13:36", a typing error corrected at 13:38), after V1, H1 and F1x/F2x, before F3x/F4x (Stage 3 started 13:35:32) and any later run

Recorded outcomes (unchanged verdicts):
- **V1 FAILED.** ICP θ was +0.0114 to +0.0151 rad per pose, against +0.0206 for the fit; median |Δθ| 0.0076. So,
  per §1.2: no frame correction is applied to any gate; T9 stays identity (map = world) with M2 timing; the
  `fit`/`icp` corrected values are informational. Escalated.
- **H1 SUPPORTED** (`timing/`). Per §4, the Week 1 stamp check is gated on the received-order reference.
- **F1x PASSED** (+0.0069 m at 0.27; −0.0195 m at 0.25).
- **F2x (pre-registered, literal) FAILED at 0.27** (minimum −0.198 m). The minimum comes from pillars that the costmap
  never marked from that viewpoint (occluded or outside the window), and from cells next to unobserved surface. That is
  sensor coverage, which no radius addresses. The F2x definition did not separate coverage from discretization.
  - Post-hoc, exploratory (`live_costmap_arc_exploratory.py`): with cells restricted to those whose whole potential
    contact arc lies in the observed (marked) arc, C27's minimum is +0.0016 m (0/18 negative) and C25's is −0.0095 m
    (6/18 negative).

Deviation and escalation:
- The §2 adoption rule is **not met** (F2x literal).
- The final configuration for §3–§5 is nevertheless **C27, provisionally**, pending the project reviewer and the user decision, because:
  - it is strictly more conservative than 0.25;
  - nothing is weakened;
  - F1x and the exploratory live analysis support it;
  - 0.25 has modeled and live-observed admitted graze poses.
- This is labelled as a deviation in every report.
- **Polygon alternative (§2 "investigated"):** offline assessment only. With MPPI `consider_footprint: false`, a
  polygon would lower the inscribed radius (rectangle half-width 0.1325 m) and admit far worse poses. A polygon helps
  only with full-footprint checking (`consider_footprint: true`, collision on lethal outline cells), which is a
  controller-behavior change outside this task. It is not tested and is recommended for the project reviewer review.

F3x and F4x run as pre-registered.

## Post-run disclosures — 2026-10-20 14:01 (after all Task 8.2 runs except the two suites; no criterion changed)

1. **Runner defect.** `run_final.sh` assigned ROS domain IDs 233–241 to its runs 4–12 (9 runs; "5–12" in the first wording of this note was wrong). They exceed 0–232 and were
   rejected by argparse before any launch (stdout kept in `final/`). They were executed once, unchanged, by
   `run_final_cont.sh` with IDs 140–148 into `final_cont/`, on the identical source (`0a19ebb1f6c7`). This is not a
   retry: no simulation had started.
2. **Forking of the F2x exploratory analysis (Gazebo safety review M1).** Two post-hoc variants were computed, in this
   order:
   - (i) `live_costmap_marked_exploratory.py`, clearance to marked surface only: C27 negative in 15/18 views
     (minimum −0.0228 m), C25 in 18/18 (minimum −0.0366 m). It is confounded by admitted cells next to the unobserved
     ends of the marked arc.
   - (ii) `live_costmap_arc_exploratory.py`, designed after seeing (i): C27 0/18 (minimum +0.0016 m), C25 6/18
     (minimum −0.0095 m). Its sensitivity is low: it catches 6/18 of C25 views, whereas the model predicts contact for
     94 % of alignments.
   - Amendment 1 cited only (ii).
3. **Walls and box corners (Gazebo safety review M3).** Offline, post hoc (`footprint/wall_corner_model.py`): the
   centre-cell rule admits a modeled graze of up to −0.025 m at 0.27 (wall 90/1000, box corner 212/700 alignments)
   and −0.037 m at 0.25. **The 0.27 "closure" holds for pillars only.**
4. **Not recorded as pre-registered:**
   - the `/map` origin quaternion (S3 records x and y only);
   - the live |M2 − held| check, computed afterwards from the stored GT (`m2_live_check.json`): 13/13 evaluable runs
     ≤ 0.0017 m, against a limit of 0.003.
5. **T9 is vacuous when AMCL never updated** (Nav2 lifecycle review F2): `pillar_rot_42` and the immobile control
   compare the prior with the spawn pose. TF and AMCL errors are not independent.
6. The first append of this section (same minute) lost the code-quoted names to shell expansion. This text replaces
   it. The shell reported "command not found" and "Permission denied" for the expanded words (console output only; no
   independent record).

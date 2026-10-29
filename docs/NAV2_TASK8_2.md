# Localization Frames, Timestamp Validity, Footprint Closure and Timeout Stop (Week 2 / Task 8.2)

Status (2026-10-20). Headless simulation only; nothing here is a real-world safety guarantee. Pre-registration:
`results/task8_2/PREREGISTRATION.md` (v1 13:20, Amendment 1 13:34:47; snapshots and hashes in `results/task8_2/stage1/`).
Evidence: `results/task8_2/`. Task 7, 8 and 8.1 evidence, criteria and verdicts are unchanged (SHA-256 manifest of all
440 files in `stage1/frozen_evidence_task7_task8_task8_1.sha256`).

| Item | Label | § |
|---|---|---|
| Map/world rigid transform | **not validated**: pre-registered V1 failed (pillar fit +0.0206 rad versus LiDAR ICP +0.011…+0.015 rad); gates keep map = world; escalated | 1 |
| M2 timing (GT interpolated at each estimate stamp) for T9 | **implemented, unit-tested**, used in all new runs | 2 |
| Week 1 `stamp ahead of /clock` failure | probe-side receipt-order artifact **demonstrated as a sufficient mechanism** (H1, stall experiment); as the cause of the Task 8.1 failure it is **supported, not proven** (no received-order data exist for that run; H2 under load not excluded); the gate now uses the DDS received-order clock | 3 |
| Costmap `robot_radius` 0.27 | **adopted provisionally (deviation)**: F1x, F3x, F4x pass; pre-registered F2x failed literally (sensor-coverage confound); exploratory live analysis supports it | 4 |
| Stop after BT timeout / cancellation from 0.15 m/s | **tested** (n = 1 each): GT stop 0.40 s, 0.03 m after the halt | 5 |
| Final regression | gated failures remain (`heldout` T7; `pillar_rot_42` refused); both full-suite runs have 1 failure each (shutdown anomalies, different tests) | 6 |

**Milestone status: checkpoint, not Definition-of-Done complete.** Open escalations: the map/world frame (§1); the
footprint tradeoff (§4: 0.27 is a provisional default that deviates from the pre-registered adoption rule, and the
wall/box-corner graze is open); intermittent shutdown anomalies (§6).

## 1. Localization frames (Stage 2)

**Frame semantics (verified):**
- Ground truth: Gazebo model `turtlebot3_waffle` in `world`. Its origin is `base_footprint` (SDF).
- `/amcl_pose.header.frame_id` = `map` (recorded per run).
- `/map`: origin (−10, −10), identity orientation.
- TF: `map → odom` (AMCL), `odom → base_footprint` (DiffDrive), unique parents (S6).
- AMCL's internal map (`nav2_amcl/map/map.hpp`) stores only `origin_x/origin_y`, so **a yaw in the map YAML would be
  silently ignored by AMCL**. Option B (a corrected map) therefore needs a resampled image, not a YAML change.

**Estimates of the map → world transform:**

| Method | θ (rad) | t (m) | Note |
|---|---|---|---|
| Rigid fit of the 9 map pillar-blob centroids (Task 8.1) | +0.0206 | (−0.029, 0.000) | LOO 0.0191–0.0217 |
| LiDAR scan → map ICP, 4 poses at rest (**V1, pre-registered**) | +0.0151, +0.0114, +0.0144, +0.0115 | (−0.022…−0.030, −0.010…+0.009) | median Δθ vs fit 0.0076 > 0.005 → **V1 FAILED** |
| ICP joint, pillars only / non-pillar only (exploratory) | +0.0131 / +0.0143 / +0.0134 | | walls and pillars agree, so it is not map non-rigidity |
| ICP self-test (known θ 0.0206, map ray-cast) | +0.0184…+0.0205 | | method bias ≤ 0.0022 rad |
| Mean AMCL yaw error over 45 stored Task 8 runs (Task 8.1) | −0.0211 | | consistent with the fit, but AMCL is not independent of noise |

- The two independent estimators disagree by 0.006–0.009 rad, which is more than the ICP's self-test bias (0.0022).
- Both agree on the sign and roughly on the translation: at the robot positions, the displacements differ by
  ≤ 0.015 m.
- A plausible cause (hypothesis, not tested): blob centroids are biased by asymmetric SLAM marking, whereas surface
  matching (as AMCL does) sees only the observed sides.
- V1's 0.005 rad tolerance was tighter than the pillar fit's own precision (θ standard error about 0.003 rad if the
  residuals are independent; Nav2/lifecycle review-pass estimate), so V1 is **inconclusive rather than a refutation**.
- In the new runs the identity-frame yaw errors range from −0.046 to +0.011 rad. A constant rotation does not describe
  them, and the `fit` correction makes position worse in several runs (for example, TS1 0.033 → 0.078 m).
- **Decision (pre-stated rule):** no frame correction is applied to any gate. T9 uses the identity convention, which
  is **unvalidated, with a known systematic map/world rotation of 0.011–0.021 rad** that consumes 22–41 % of the yaw
  budget.
  - Every new run records the errors under both candidate transforms (`T9w_fit`, `T9w_icp`, informational).
  - The pinned map is unchanged.
- **Escalated** for review. Options:
  - (a) a map rendered from the known world geometry (a new versioned asset, map = world by construction, all
    frame-dependent results re-run);
  - (b) a T9 frame-uncertainty allowance of about 0.01 rad, which would be a criteria change.

## 2. Timestamp validity (M2)

- **Historical classification is unchanged.** D1 (AMCL stamp − last GT sample at or before it) > 0.010 s in 5/16
  Task 8.1 runs (`stage1/historical_d1_classification.txt`): `t81_reg_around` 0.015, `t81_reg_heldout` 0.015,
  `t81_reg_heldout8` 0.012, `t81_reg_unmapped` 0.015, `t81_f3_pillar_rot_42` 0.015.
  - These stay timing-criterion failures.
  - The cause is structural: GT arrives at about 60 Hz, quantized to the 3 ms physics step (gaps 0.015/0.018 s), so a
    nearest-before match is up to 0.018 s old.
- **M2** (`nav2_checks.localization_m2`, `motion_stats.interpolate_pose`):
  - GT is linearly interpolated at each estimate's own stamp (yaw along the shorter arc). Both the AMCL pose and the
    TF `map → base_footprint` (at its transform stamp) are compared this way.
  - Valid only if the bracketing GT samples are ≤ 0.040 s apart. Otherwise T9 fails as invalid.
  - The harness spins 0.3 s more after the TF lookup, so that the GT series brackets the TF stamp.
  - Unit tests cover exactness, the ±π wrap, gap and range rejection, invalid timing never passing, and legacy T9 kept
    as informational.
- In the new runs, D1 under the old procedure is still reported and still exceeds 0.010 s in some runs (for example,
  0.012 s in `t82_f4_around`). M2 brackets were 0.015–0.018 s.

## 3. Week 1 timing failure (`test_startup_repeatability[2]`, Task 8.1)

- **Mechanism, demonstrated as sufficient** (`results/task8_2/timing/`; one run each, at rest, low load):
  - The Week 1 lag is `probe's last processed /clock − stamp`.
  - The probe records the DDS `received_timestamp` of every `/clock`, `/odom` and `/imu` message.
  - With a 60 ms busy callback every 0.5 s in the probe (simulating a stall; the failing suite run had load average
    5.3), the legacy metric reports odom stamps up to **0.057 s** "ahead" (41 samples), and IMU 0.027 s (269 samples).
  - The received-order metric (latest `/clock` received at or before the message, running max) reports **0** in both
    runs.
  - Without a stall, the two metrics agree.
- So, in these runs, the stamp was never ahead of the simulation clock at reception. The probe's single-threaded
  executor handled queued `/clock` messages after a later sensor message.
- The historical failure has the same signature (load average 5.3, lag means about 0), but its received-order data do
  not exist, so H1 as its cause is supported, not proven.
- Recommended: about 20 startups under suite-like load with received-order data. Also note that the received-order
  gate keeps the one-step tolerance from Task 5, so a genuine one-step-ahead event would pass silently.
- **Correction:**
  - `scenario_probe.Recorder` records received timestamps.
  - `baseline_experiments` computes `rx_lag_*`.
  - `criteria.evaluate_startup` gates `*_stamp_lag` on them.
  - The processed-clock version is kept as an informational check (`*_stamp_lag_processed_clock`).
  - Unit test `test_received_order_clock_removes_the_processing_order_inversion` reproduces the inversion.
- The Task 8.1 failure stays recorded as a failure of the legacy metric.
- This also explains the Task 5 one-step exception, which was "not isolated" there.

## 4. Footprint (Stage 3)

**Geometry and grid (F1x, exact model):**
- Under MPPI's centre-cell rule (`consider_footprint: false`, collision at cost ≥ 253):
  - 0.25 admits a rear-corner graze of up to **−0.0195 m** (2,359/2,500 grid alignments).
  - **0.27: +0.0069 m** (0/2,500 alignments).
- Per face at 0.27 (heading ±10°): front 0.173 m, rear 0.049 m, side 0.096 m.
- The rear corner (0.2370 m from `base_footprint`) is the binding point.

**Live costmap (F2x):**
- Nav2 at 3 poses × {0.25, 0.27}; every admitted local-costmap cell versus the physical footprint.
- **Pre-registered result: FAILED at 0.27** (minimum −0.198 m). The negative values come from pillars that the costmap
  never marked from that single viewpoint (occluded or outside the 3 × 3 m window), and from cells next to unobserved
  surface: sensor coverage, which no radius addresses.
- Two exploratory, post-hoc variants were computed, in this order:
  - (i) Clearance to *marked* surface only: 0.27 is negative in 15/18 pillar views (minimum −0.0228 m), and 0.25 in
    18/18 (minimum −0.0366 m). This variant is confounded by admitted cells beyond the unobserved ends of the marked
    arc.
  - (ii) Designed after seeing (i): cells whose whole potential contact arc lies inside the marked arc. Minima:
    **0.27: +0.0016 m** (0/18 negative); **0.25: −0.0095 m** (6/18 negative).
- Variant (ii) has **low sensitivity**: it catches only 6/18 of the 0.25 views, whereas the model predicts contact for
  94 % of grid alignments. It does not establish closure; it only fails to contradict it for pillars.
- Three small negatives at 0.27 remain in the pre-registered F2x on observed pillars (−0.007 to −0.011 m). They come
  from cells next to visible but unmarked surface; the same value occurs at 0.25 for one pillar, so the radius does
  not address it.

**Flat walls and box corners** (post hoc, after the safety review pass; `footprint/wall_corner_model*.py`):

| robot_radius | Worst admitted clearance, wall | Worst admitted clearance, 90° box corner |
|---|---|---|
| 0.25 | −0.037 m (711/1000 alignments in contact) | −0.037 m (651/700) |
| **0.27** | **−0.025 m** (90/1000) | **−0.025 m** (212/700) |
| 0.28 | −0.013 m (49/1000) | −0.013 m (116/700) |
| 0.30 | +0.013 m (0/1000) | +0.013 m (0/700) |

- **The 0.27 closure holds for the round pillars only.** Under the centre-cell rule, a flat face or a box corner
  still admits a modeled rear-corner graze of up to 2.5 cm.
- About 0.30 would close every modeled case. That would narrow the pillar-gap centre corridor to about 0.19 m, which
  is not tested.

**Physics contact controls (F3x, `sim_headless`, direct commands):** the indicator fired in all three cases, and the
model clearance at onset was within ±0.001 m.

| Case | Start clearance | Indicator onset | Model clearance at onset | Pass |
|---|---|---|---|---|
| front (camera face) | 0.0805 m | 0.93 s | −0.0007 m | yes |
| rear | 0.0795 m | 0.90 s | +0.0003 m | yes |
| rotate_corner | 0.0470 m | 2.35 s (0.682 rad; contact predicted at 0.64 rad, indicator lags 1 cm of push) | +0.00003 m | yes |

This replaces Task 8.1's drift indicator, which missed grazing contact while turning (Task 8.1's verdict is unchanged).

**Navigation with 0.27 (F4x, `configs/C27.yaml`):**

| Run | Result | t (s) | Recoveries | T4 pillar (m) | Note |
|---|---|---|---|---|---|
| around | SUCCEEDED | 19.4 | 0 | 0.236 | 0.8 m gap |
| start2 | SUCCEEDED | 17.1 | 0 | 0.188 | 0.8 m gap |
| heldout | SUCCEEDED | 37.9 | 0 | 0.235 | across the field |
| pillar_rot_45 | SUCCEEDED | 6.5 | 0 | 0.070 | 3.06 rad turn 0.30 m from the pillar surface; T5 (map) 0.021 fails, as in Task 8.1 near pillars |
| pillar_rot_42 | **ABORTED by the 90 s tree** | 90.0 | 10 | 0.117 | did not rotate (−0.004 rad); collision monitor APPROACH; no contact (T6 drift 0.0001 m). Succeeded at 0.25 in Task 8.1 (minimum 0.044 m) |

**Decision (escalated):**
- The pre-registered adoption rule is **not met** (F2x literal), so 0.27 is adopted **provisionally** (Amendment 1),
  flagged for review.
- The wall/box-corner result means that no circular radius tested here closes the modeled centre-cell graze for all
  obstacles while keeping the 0.8 m pillar gaps comfortable. The safety/navigation tradeoff is **not resolved**.
- Options for the next review step:
  - (a) radius about 0.30, with gap navigation re-tested;
  - (b) full-footprint checking (`consider_footprint: true`, rasterized on the same 5 cm grid, so also not exact);
  - (c) quantify the collision monitor's continuous polygon check (inscribed 0.2745 m, live scan points) as the
    binding layer. This is plausibly about 0.04 m of floor, but it is not verified.
- Reasons:
  - it is strictly more conservative than 0.25;
  - nothing is weakened (inflation, costs, collision monitor, watchdog unchanged);
  - 0.25 has modeled and live-observed admitted graze poses.
- **Cost:** in-place rotation within about 0.27 m of a pillar surface is now refused. That is safe, but it is a liveness
  trap that only the 90 s tree ends.
- +0.007 m (modeled) and +0.002 m (live) are **discretization closures, not safety margins**. Localization error,
  scan noise and unobserved surfaces exceed them.
- **Polygon (assessed offline, not tested):** with centre-cell checking, a polygon lowers the inscribed radius to the
  rectangle half-width (0.1325 m) and is much worse. It helps only with full-footprint checking
  (`consider_footprint: true`), a controller change recommended for the next review step.
- The collision monitor follows the published footprint (inscribed 0.2745 m, coverage margin 0.042 m, subscribed;
  O7/F5x).

## 5. Navigation timeout and physical stop (Stage 4)

Final configuration, one run each, robot following the `heldout` path at about 0.15 m/s:
- **TS1:** test-only tree `bt/…timeout12s.xml`, identical to production except `msec`.
- **TS2:** production 90 s tree, harness `CancelGoal` at 12 s.

| | TS1 BT timeout | TS2 client cancel |
|---|---|---|
| Event order (sim s after send, probe receipt) | 12.024 BT node `Failed to get result for follow_path in node halt!`; 12.027 `Aborting handle` / **ABORTED**; 12.033 controller "Cancellation was successful. Stopping the robot." | 12.027 controller "Stopping the robot"; 12.036 `Goal canceled` |
| Halt instant t_h (earliest of controller log and result) | 12.027 (result receipt; the controller's halt log arrived 6 ms later, but see the note on ordering below) | 12.027 (controller log) |
| GT speed at t_h | 0.152 m/s | 0.152 m/s |
| First zero after t_h: cmd_vel_nav / smoothed / cmd_vel / actuator | 0.006 / 0.285 / 0.306 / 0.309 s | 0.000 / 0.288 / 0.297 / 0.303 s |
| **GT stop** (≤ 0.01 m/s, held 1 s) | **0.402 s** | **0.399 s** |
| Travel after t_h | 0.031 m | 0.032 m |
| Nonzero actuator input after stop | 0 | 0 |
| Pass (P1–P5: moving ≥ 0.05, stop ≤ 1.0 s, travel ≤ 0.10 m, no nonzero after, single owner) | **all** | **all** |

- **Ordering note.** Event times are the probe's processed clock at receipt, which has the §3 artifact, so a 6 ms
  difference is not a reliable ordering.
  - That ABORTED can precede the controller's halt follows from the mechanism instead:
    `BtActionNode::halt()` waits about 20 + 20 ms (server and cancel timeouts) for `follow_path`, then gives up and
    logs "Failed to get result … in node halt!" (installed `bt_action_node.hpp`).
  - The controller runs at 20 Hz (a 50 ms period), so it can see the cancel after the BT has already given up.
  - The physical stop is established by GT, not by the result.
- The deceleration follows the smoother's 0.5 m/s² ramp: 0.15 → 0 in 0.3 s, as expected.
- A watchdog timeout followed 0.77–0.78 s after t_h, about 0.37 s after the stop: the zero stream ended, and the
  watchdog applied zero (fail-safe direction). In TS2 this falls inside the harness's goal window and fails N2 (kept).
- **What the timeout is and is not:**
  - It is specific to `navigate_to_pose`; `navigate_through_poses` keeps the upstream tree.
  - It runs on the wall (steady) clock.
  - 90 s is tuned to this arena (≥ 2.3× the longest final-trial goal).
  - It bounds a goal but does **not** prove that the robot cannot oscillate until the deadline.
  - ABORTED precedes the controller halt, so the result alone is not evidence of stopping.
  - The production 90 s timer firing while moving was **not** tested: no goal in this arena keeps the robot moving
    for 90 s while satisfying the progress checker. Its mechanism is identical to TS1 apart from the period.
  - Preemption, and timeouts during Spin/BackUp, were not tested.

## 6. Final verification (frozen source `0a19ebb1f6c7`, package params = C27 apart from comments)

**Runner defect.** `run_final.sh` gave its runs 4–12 (9 runs, IDs 233–241) ROS domain IDs above 232. They were rejected before launch, then
executed once, unchanged, into `final_cont/` (not retries; disclosed in the pre-registration).

One run each; tables in `final/summary.md` and `final_cont/summary.md`:

| Run | Result | t (s) | Recoveries | Gated failures | T4 pillar (m) | M2 AMCL error (m, rad) |
|---|---|---|---|---|---|---|
| ctl_rotate | SUCCEEDED | 6.4 | 0 | – | – | 0.019, −0.013 |
| ctl_immobile (smoother bounds 0) | ABORTED by the 90 s tree | 90.0 | 11 | (expected) T1, T2, T3, T7, T10, N1, N2 | – | vacuous (no AMCL update) |
| turn | SUCCEEDED | 13.4 | 0 | – | 0.684 | 0.041, −0.025 |
| around | SUCCEEDED | 20.7 | 0 | – | 0.222 | 0.024, −0.029 |
| start2 | SUCCEEDED | 19.2 | 0 | – | 0.217 | 0.055, +0.005 |
| heldout | SUCCEEDED | **54.6** | 0 | **T7** (> 45 s) | 0.228 | 0.033, −0.009 |
| heldout8 | SUCCEEDED | 36.8 | 0 | – | 0.230 | 0.056, −0.007 |
| unmapped | SUCCEEDED (O1–O7 pass) | 20.5 | 0 | – (U1 box clearance 0.183 m) | 0.537 | 0.046, −0.023 |
| pillar_rot_42 | refused; harness cancel at 90 s sim (CANCELED) | 92.0 | 10 | T1, T3, T7, T10, N1, N2 | 0.117 | vacuous |
| cm (0.10 m/s) | **C1–C7 all pass** (minimum clearance 0.209 m, 0 watchdog timeouts during injection, zero at actuator 0.03 s) | | | – | | |

Notes on these runs:
- **Immobile control:** the progress checker fired at 10.07 s (≤ 15 s), the goal ended at 90.0 s by the BT tree, and
  there was no motion and no contact. It passes its control criteria.
- **heldout:** 25.1 s of in-place rotation and 13.2 rad of yaw travel, against 37.9 s in Stage 3 under the same C27
  radius. Its T7 failure is kept.
- **pillar_rot_42:** the harness's 90 s (sim) limit beat the 90 s wall-clock tree this time; it was the other way in
  Stage 3. This is the race noted in Task 8.1.
- **Localization:** T9 (M2) passed in all evaluable final runs. The largest M2 AMCL errors in the final runs were
  0.056 m and 0.029 rad. Across all Task 8.2 runs, the largest yaw error was 0.046 rad (`t82_f4_pillar_rot_45`):
  92 % of the 0.05 rad budget, a thin margin given the unresolved map/world rotation.
  The live |M2 − held| check passed in 13/13 evaluable runs (≤ 0.0017 m).
- **D1** (the old procedure) still exceeds 0.010 s in some new runs: 0.012–0.015 s in 5 of 16 runs, reported, not
  gated.
- **Command chain:**
  - S8 (single `/cmd_vel` owner: `collision_monitor` → `ros_gz_bridge`) passed in every run.
  - Routing: controller, behaviors and docking → `cmd_vel_nav` → smoother → collision monitor → `/cmd_vel`.
  - Watchdog plugin SHA-256 `29b3378b…` unchanged.
  - Watchdog timeouts occurred only in the fail-safe direction (after stops or holds).

**Full suite, twice, identical source** (fingerprint `0a19ebb1f6c7` before and after each run; `results/task8_2/suite/`):

| Run | Window | Result | Failure |
|---|---|---|---|
| 1 | 13:58–14:09 | 189 tests, **1 failure** | `test_nav2_cm_sim::test_collision_monitor_stops_robot_before_pillar`: C1–C7 all pass, but `shutdown_ok` is false. `ros2 launch` lingered until SIGTERM (16 s) after gz had exited through its service (0.5 s) and all 18 processes had finished cleanly; a stray world file was left. Two single-threaded offline model scripts were running during this run |
| 2 | 14:09–14:21 | 189 tests, **1 failure** | `test_wheel_separation_regression::test_default_model_rotation_matches_command_in_both_directions`: `gz sim` did not terminate within 5 s of SIGINT and was SIGKILLed (the test asserts a clean shutdown) |

- **The difference between runs is in shutdown only:** a different test failed in each run, and both failures are
  shutdown anomalies.
- No functional assertion failed in either run.
- The Week 1 startup tests (`test_startup_repeatability[0..2]`) passed in both runs. In run 2 `[2]`, the legacy
  processed-clock odom lag reached −0.003 s while the received-order lag was 0.0.
- No leftover simulation processes after either run. `suite/leftovers_run2.txt` lists only the driving session's own waiting
  shell, which matched the pattern.
- Two stray `/tmp/rar_world_*.sdf` files remain from the lingering-launch cases. They are left in place as evidence.

**Shutdown anomalies in Task 8.2** (classified separately; none retried):
- **Lingering `ros2 launch` until SIGTERM, plus a stray world file:**
  - `t82_ctl_immobile`;
  - suite run 1, the cm test;
  - (Task 8.1: `t81_f3_pillar_rot_42`).
- **gz SIGINT → SIGKILL escalation:** suite run 2, the wheel-separation test.
- These are open intermittent issues. Their cause is not established.

**Source provenance.**
- Stage 3 ran at fingerprint `8dd8026e7809` (56 files) with `--params-file configs/C27.yaml`.
- The final runs and both suites ran at `0a19ebb1f6c7`. In between, only `params/nav2_params.yaml` (`robot_radius`
  0.27 and its comment) and `nav2_checks.py` (`NAV2_ROBOT_RADIUS` and its comment) changed, both at 13:42:19 (file
  times).
- The Task 7/8/8.1 evidence manifest re-verified at the end: 440/440 OK (`stage1/frozen_evidence_reverify_end.txt`).
  Only Python cache files were written under `results/task8_1/__pycache__`.

## 7. Original failed gates versus new outcomes

| Historical failure (unchanged) | New Task 8.2 outcome (separate) |
|---|---|
| Task 8.1 T9 `t81_reg_start2` (yaw −0.053) and `t81_reg_heldout8` (position 0.123) | T9 (M2, identity frames) passed in every evaluable new run; `start2` −0.012 / +0.005 rad, `heldout8` 0.056 m. The map/world systematic is unresolved, so this does not show that the earlier failures were artefacts |
| Task 8.1 D1 > 0.010 s in 5/16 runs | Still failing D1 under the old procedure in new runs; M2 replaces it for new gates (validated 13/13) |
| Task 8.1 C7 in `t81_reg_cm` | C7 passes in `t82_fin_cm` and in both suite cm tests (one run each) |
| Task 8.1 F2 rear-corner drift criterion not met | Its verdict is unchanged; the new motion indicator validates front, rear and rear corner (F3x) |
| Task 8.1 suite: 1 failure (`test_startup_repeatability[2]`, legacy metric) | Mechanism demonstrated; gate changed; the startup tests pass in both suites |
| Task 8.1 footprint F1 residual risk at 0.25 | Pillars: closed in the model at 0.27. Walls and box corners: **still open** (−0.025 m modeled) |

## 8. Limitations

- One run per configuration and per scenario. Deterministic physics, but non-deterministic sampling. These are not
  rates.
- Map/world frame unresolved (§1). T9 can be vacuous without AMCL updates, and its TF part is not independent of AMCL.
- Footprint closure is pillar-only and model-based. The collision monitor's continuous floor is unquantified.
  Liveness: `pillar_rot_42` is now refused.
- Stop criteria use linear speed only. The production 90 s timer while moving, timeouts during Spin/BackUp/Wait,
  preemption and `navigate_through_poses` were not tested.
- Event ordering at the 10 ms scale is unreliable, because log and command times use the probe's processed clock (the
  same artifact class as §3).

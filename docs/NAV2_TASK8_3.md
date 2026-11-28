# 0.30 m Circular Footprint Validation (Week 2 / Task 8.3)

Status (2026-10-20). Headless simulation only; nothing here is a real-world safety guarantee, and nothing here shows
that 0.30 m guarantees collision-free navigation. Pre-registration: `results/task8_3/PREREGISTRATION.md` (v1 14:53,
outcome notes; snapshots and hash log in `results/task8_3/stage_a/`). Evidence: `results/task8_3/`. The user selected
`robot_radius` 0.30 m. Task 7–8.2 criteria, results and verdicts are unchanged; the 0.25 m (Task 8, 8.1) and 0.27 m
(Task 8.2) experiments stay in their own documents and directories.

**Pre-registered decision: NOT ACCEPTED** (§4 of the pre-registration). See § 7 for what failed and why.

## 1. Configuration (K1–K3)

**K1 PASS.** The YAML differs from the Task 8.2 configuration only in `robot_radius` (0.27 → 0.30, both costmaps, plus
the comment). `nav2_checks.NAV2_ROBOT_RADIUS` is 0.30. Two scenarios were added: `heldout83` (seeded draw) and
`pillar_rot_50`.

**K2 PASS.** Runtime readback via the rclpy parameter client, identical at all 4 launches:

| Node | Value |
|---|---|
| local and global costmap | `robot_radius` 0.3, `footprint_padding` 0.01, inflation 0.7 / 3.0, resolution 0.05 |
| controller_server | `FollowPath.CostCritic.consider_footprint` false, `near_collision_cost` 253, primary MPPI, `simulate_ahead_time` 1.0 |
| velocity_smoother | max [0.15, 0, 0.5], min [0, 0, −0.5], accel [0.5, 0, 1.0], decel [−0.5, 0, −1.0], timeout 0.5 |
| collision_monitor | polygons [FootprintApproach], `footprint_topic` `/local_costmap/published_footprint`, action approach, `time_before_collision` 1.2, source scan |

**K3 FAILED (literally).**
- The published footprints have 16 vertices, inscribed radius 0.30398 m and a collision-rectangle margin of 0.071 m.
  `collision_monitor`, `behavior_server` and `docking_server` subscribe to the local one.
- The circumscribed radius is **0.3141 m**, against the pre-registered 0.31 ± 0.002.
- The prediction was wrong: Nav2 pads each vertex by 0.01 m in x and y, so diagonal vertices lie at r + 0.0141. The
  Task 8.2 data shows the same (0.2841 m at 0.27).
- No safety property depends on the 0.31 value, but the criterion is kept as failed.

**Collision-monitor compatibility (runtime readback).**
- The monitor does not read `robot_radius`. It reads the published local footprint, which at runtime is the 0.30 m
  polygon (circumscribed 0.3141 m), so its approach polygon grew with the radius.
- Consequence (n = 1, inference about the mechanism): `pillar_rot_45` was frozen by the monitor's APPROACH from 0.07 s
  (121 interventions). Any obstacle closer than about 0.31 m to the base origin can freeze the robot until the 90 s
  tree ends. This is a fail-safe stop, but also a liveness trap.

## 2. Geometry and discretization (G1–G3)

- **G1 PASS:** the farthest collision point (rear box corner, 0.2370 m) lies inside the inscribed radius 0.3040 m, with
  a 0.067 m margin.
- **G2, exact centre-cell model** (installed rule: MPPI `CostCritic` `inCollision` treats a centre cost ≥ 253 as a
  collision; inflation marks 253 at cell-centre distance ≤ inscribed):

| Obstacle | 0.25 (Task 8.1/8.2) | 0.27 (Task 8.2) | **0.30 (Task 8.3)** |
|---|---|---|---|
| Round pillar (2,500 alignments) | −0.0195 m | +0.0069 m | **+0.0284 m**, 0 in contact |
| Flat wall (1,000) | −0.037 m | −0.025 m | **+0.0130 m**, 0 in contact |
| 90° box corner (700) | −0.037 m | −0.025 m | **+0.0130 m**, 0 in contact |
| 0.8 m pillar gap passable | – | – | **100/100 alignments**, 3 admitted cells at the gap centre |

- These are modeled discretization closures, **not safety margins**. The model assumes complete marking of the
  observed surface and no localization or odometry error.
- **G3 PASS (live local costmap, 4 launches):**
  - Every observed view (≥ 90 % of the visible surface marked) has a worst admitted clearance ≥ +0.0006 m, including
    the spawned box at +0.0125 m.
  - Unobserved views (occluded, outside the window or grazing) are coverage-limited. They are not footprint failures,
    and no radius would address them.
  - **Control:** the same code on the stored Task 8.2 data finds 0.25: 6/11 observed views negative (minimum
    −0.0095 m), and 0.27: 0/13. So G3 discriminates.

**G4, physics contact controls: 3/5 PASS, 2 FAILED.**

| Case | Model clearance at indicator onset | Result |
|---|---|---|
| front (camera face, pillar) | −0.0007 m | pass |
| rear (pillar) | +0.0003 m | pass |
| rotate_corner (pillar; onset 0.686 rad, predicted 0.634) | +0.00003 m | pass |
| box_face_rotate | **+0.059 m** at 1.03 rad (predicted contact 2.115 rad) | **FAIL** |
| box_corner_rotate | **+0.059 m** at 1.03 rad (predicted 2.46 rad) | **FAIL** |

- The 1 cm displacement indicator fired from ordinary in-place-rotation drift. The robot centre moved 0.030–0.035 m
  during the 12 s turns, and Task 8.2's `pillar_rot_45` similarly drifted 0.025 m over 3 rad.
- Exploratory (post hoc): along the GT path, the model clearance reached 0.0002 m (face) and 0.0 m (corner) at about
  7.7 s and 8.9 s, roughly at the predicted angles once the drift is included.
- **Flat-face and box-corner contact geometry is therefore not validated by physics in Task 8.3.** The indicator needs
  redesigning, for example a drift-compensated or yaw-rate-based contact signal.

## 3. Navigation (Stage D), package configuration at 0.30, fingerprint `a5d965e09e76`, one ID per run, no retries

| Run | Result | t (s) | Recoveries | Gated failures (Task 7 gate, reported) | T4 pillar (m) | M2 AMCL (m, rad) |
|---|---|---|---|---|---|---|
| rotate | SUCCEEDED | 6.4 | 0 | – | – | 0.034, −0.024 |
| turn | SUCCEEDED | 13.3 | 0 | – | 0.680 | 0.031, −0.038 |
| around ×3 | 3/3 SUCCEEDED | 20.6 / 19.8 / 19.9 | 0 | – | 0.237–0.244 | ≤ 0.036, ≤ 0.024 |
| start2 ×3 | 3/3 SUCCEEDED | 20.8 / 26.4 / 20.8 | 0 | – | 0.203–0.226 | ≤ 0.067, ≤ 0.026 |
| heldout ×3 | 3/3 SUCCEEDED | 39.1 / 37.5 / **46.9** | 0 | run 3: **T7** (> 45 s) | 0.226–0.236 | ≤ 0.053, ≤ 0.041 |
| heldout8 | SUCCEEDED | 37.2 | 0 | – | 0.223 | 0.054, −0.008 |
| **heldout83** (new seeded held-out) | SUCCEEDED | 36.8 | 0 | – | 0.236 | 0.017, +0.007 |
| **unmapped** | **ABORTED** by the BT | 54.3 | 21 | T1, T2, T3, T7, T10, N2 | 0.540 (box 0.119) | 0.014, −0.001 |
| pillar_rot_50 | SUCCEEDED | 6.8 | 0 | – | 0.123 | 0.016, −0.036 |
| pillar_rot_45 | refused, ended by the 90 s tree | 90.0 | 10 | T1, T3, T7, T10, N2 | 0.147 | vacuous (no AMCL update) |

- **Safety:** NS1–NS4 pass in all 20 runs (`safety_eval.json`). NS1 covers pillars and the box, not walls.
- **Narrow gaps.** With 0.304 m inscribed (a 0.608 m modeled diameter), the 0.8 m pillar gaps were passed in 6/6
  `around` and `start2` runs. Minimum footprint–pillar clearance was 0.203 m, and there were 0 recoveries.
- **unmapped (aborted by the BT, infeasible; no contact in this one run).** Relabelled after the third review: this is a
  planner/controller/recovery liveness failure, not a demonstrated safety function, and the collision monitor never acted.
  - The robot stopped at (−2.29, −0.245), about 0.2 m south of the box line at the entrance of the west detour. It
    never entered the passage.
  - Mechanism: MPPI "Optimizer fail to compute path" → "Controller patience exceeded" → Spin/BackUp exiting on
    "Collision Ahead". There were 39 replans and 0 collision-monitor interventions, and the BT aborted after its
    retries.
  - No contact was observed in this one run (box clearance 0.119 m, T6 within limits).
  - **Hypothesised constraint (offline, post hoc, `results/task8_3/unmapped_bottleneck.py`; not demonstrated):** the
    faithful model's widest-route bottleneck is 0.350 m centre-to-obstacle-cell, *admitted* at 0.30 (0.046 m above the
    0.304 m inscribed radius), so it does **not** by itself predict the abort. Only the variant chosen after the result
    (all obstacles grown by one 5 cm cell) gives 0.300 m: blocked at 0.30, open at 0.25 and 0.27. That is a 4 mm
    difference on a 5 cm lattice. No live-costmap dump at the failure exists, and the bottleneck location is not reported.
  - Supporting observation (reviewer): the stop pose (−2.292, −0.245) is about 0.35 m from the box's south-west corner
    (−2.0, −0.05), matching the modeled 0.350 m.
  - The pre-registration's "0.825 m gap" named the wrong constraint. Task 8 had documented the detour narrowing to
    about 0.6 m, so the failure was predictable.
  - Its O1–O7 setup checks passed. It succeeded at 0.25 (Task 8) and 0.27 (Task 8.2).
- **Liveness.** In-place rotation 0.30 m from a pillar surface (`pillar_rot_45`) is now refused; at 0.35 m
  (`pillar_rot_50`) it works.

## 4. Collision monitor, watchdog and stop (Stage E)

- **`t83_cm`: C1–C7 pass.** The collision monitor reports APPROACH and scales the injected 0.10 m/s command. The
  reduced command reaches the actuator. GT stops with a minimum clearance of 0.238 m. Zero reaches the actuator 0.23 s
  after injection ends.
- Routing: `/cmd_vel` has one publisher (`collision_monitor`) and one subscriber (`ros_gz_bridge`), with S8 passing
  in every run. The watchdog plugin SHA-256 `29b3378b…` is unchanged.
- **Stop trials:**
  - TS1 (12 s BT timeout): halt from 0.152 m/s; GT stop 0.414 s, travel 0.030 m.
  - TS2 (client cancel): halt from 0.152 m/s; GT stop 0.375 s, travel 0.027 m.
  - P1–P5 pass in both. The first zero reaches the actuator 0.27–0.32 s after the halt (smoother ramp).
- **Watchdog timeouts** (stored evaluator `results/task8_3/safety_eval.py`): every timeout followed a zero last
  input, and none cut off a nonzero command.
  - In the other runs, timeouts occurred only with the robot stationary: after the result, or inside the goal window
    during held zeros in the refusals, the immobile control and `unmapped`'s Wait recoveries. There, N2 fails as a
    rule artifact.
  - 5 runs (around_2, around_3, start2_1, TS1, TS2) had one timeout about 0.7 s after the result or halt. The
    pre-registered rule classifies these as "during motion", because GT was still decelerating within the 0.5 s
    look-back.
  - All are in the fail-safe direction (zero applied).
- **Immobile control:** first progress failure at 10.07 s; the goal ended by itself (ABORTED at 90.0 s); no motion.
  Pass.

## 5. Pre-registered decision

| § 4 item | Result |
|---|---|
| 1. K1–K3 | **FAIL** (K3 circumscribed-radius prediction 0.31, actual 0.3141; K1, K2 pass) |
| 2. G1, G2p/w/c | PASS |
| 3. G4 (5 contact controls) | **FAIL** (2 box cases: the indicator fired from rotation drift) |
| 4. G3 | PASS (discriminating) |
| 5. Safety (NS1–NS4, C1–C7, P1–P5) | PASS |
| 6. Feasibility | **FAIL** (`unmapped` aborted) |
| 7. Immobile control | PASS |

**Result: NOT ACCEPTED** (reject on items 1 and 3; infeasible on item 6). Escalated.
- The working tree keeps the user-selected 0.30 m, with no silent change.
- 0.30 m is **not** described as validated.
- No safety criterion failed in any 0.30 m run (NS1–NS4 stored in `safety_eval.json`).

Points for the next review step:
- (a) K3 failed because of a mis-specified prediction (Nav2's per-axis padding), not because of any property of the
  footprint.
- (b) The box-contact physics remains unvalidated until the contact indicator is redesigned.
- (c) The `unmapped` scenario's only detour has a marginal modeled bottleneck (0.35 m centre clearance, 0.30 m with
  one-cell thickening), which is a hypothesis for the abort, not a demonstrated cause. Options: treat the abort as an
  expected outcome for this robot size (needs an explicit expected-refusal label and a v2 pre-registration), redesign
  the scenario, or reconsider the radius. This is a
  navigation/safety tradeoff for the next review step and the user.

## 6. Comparison with 0.25 and 0.27 (all historical results unchanged)

| | 0.25 (Task 8/8.1) | 0.27 (Task 8.2) | 0.30 (Task 8.3) |
|---|---|---|---|
| Modeled worst graze: pillar / wall / box corner | −0.020 / −0.037 / −0.037 m | +0.007 / −0.025 / −0.025 m | +0.028 / +0.013 / +0.013 m |
| Live observed-view minimum (G3 method; the positive minima are selection-boundary values, not margins) | −0.0095 m (6/11 negative) | +0.00004 m (0/13) | +0.0006 m (0/16) |
| Admitted live cells able to reach *marked* surface (post hoc) | 6 views, all negative | none | none (incl. box) |
| pillar_rot_42 / 45 / 50 | succeeded / – / – | refused / succeeded / – | – / refused / succeeded |
| unmapped | succeeded (Task 8, 8.2) | succeeded | **aborted by the BT (no contact in this run)** |
| Gap scenarios | succeeded | succeeded | succeeded (6/6, plus heldout 3/3) |

## 7. Full regression (Stage F), identical source `a5d965e09e76` before and after each run

| Run | Window | Result | Failures |
|---|---|---|---|
| 1 | 15:23–15:35 | 191 tests, **1 failure** | `test_startup_repeatability[0]`: gz failed to stop after SIGINT and SIGTERM and was SIGKILLed; all functional and stamp checks passed (legacy IMU lag −0.003 s, received-order lag 0.0) |
| 2 | 15:35–15:47 | 191 tests, **2 failures** | `test_watchdog_sim::test_plant_stale_command_stops_and_bridge_crash` (gz exit −9 after escalation); `test_wheel_separation_regression::test_default_model_rotation_matches_command_in_both_directions` (gz SIGKILL, the same test as Task 8.2 run 2) |

- **Neither suite run is passing.** All failures are gz shutdown escalations; no functional assertion failed.
- Offline analysis scripts ran during run 2.
- Before Stage F, unit tests passed (131, 27 skipped). `results/COLCON_IGNORE` now limits `colcon list` to
  `rar_gz_watchdog` and `rar_sim_bringup`.
- **Shutdown anomalies across Task 8.3:**
  - gz SIGKILL escalation in 3 suite tests;
  - `t83_start2_1`: `ros2 launch` lingered until SIGTERM (16 s), leaving a stray world file. The launch log has no
    signal-handling lines, as in Task 8.2.
  - Three stray `/tmp/rar_world_*.sdf` files from lingering launches were left in `/tmp` at the time. They are gone
    after the machine restart (boot 2026-10-21 11:36); their existence is documented only here and in the launch logs.

## 8. Limitations that stay open

- **Map/world alignment is unresolved** (Task 8.2). T9 uses identity frames, can be vacuous when AMCL never updates,
  and its TF part is not independent of AMCL.
- **Historical failures stay failures:**
  - Task 7/8 gates;
  - Task 8.1 T9, D1 (5/16) and C7;
  - Task 8.2 F2x;
  - the full-suite failures in Task 8.1 (1) and Task 8.2 (1 per run).
- **Footprint:**
  - In-place rotation drift (0.025–0.035 m over long turns) exceeds every modeled closure.
  - The G2 wall and corner sweeps are coarse (5°/15°, 5 mm).
  - G2 does not model localization or odometry error, costmap latency, thin objects or concave corners.
  - The closures are model-based. Coverage gaps (unobserved surface) are not addressed by any radius.
  - Flat-face and corner contact is not physically validated (G4).
  - `consider_footprint` remains false.
  - The collision monitor's continuous floor is unquantified.
- **Shutdown instability:** lingering launches until SIGTERM, and gz SIGKILL, recur (cause not established).
- **The 90 s timeout:**
  - It is NavigateToPose-only, wall-clock and tuned to this arena.
  - It does not prevent oscillation until the deadline.
  - The production timer firing while moving was not tested.
- **The collision monitor** acts on LiDAR points at 0.15–2.0 m height only. Its `approach` behavior was tested at
  0.10 m/s toward one pillar.
- **Not started:** waypoint missions and mission logging (Week 2 roadmap items).
- One run per configuration except the gap scenarios (×3). These are not rates.

## 9. Evidence inventory and hygiene (resume check, 2026-10-21, read-only; nothing deleted, staged or altered)

Resume state: `main`, HEAD `a87e5403…`, index empty (32 top-level working-tree entries), fingerprint `a5d965e09e76` (56
files, unchanged), no ROS, Gazebo or test process, no `/tmp/rar_world_*.sdf` left. The 736-file historical manifest
(`stage_a/frozen_evidence_task7_to_task8_2.sha256`) verifies. `runs/frozen_sha256.txt` and `configs/SHA256SUMS` verify
for everything except the living `PREREGISTRATION.md` (see below).

| Item | Finding |
|---|---|
| Files (on disk, excluding `__pycache__`) | task7 105, task8 221, task8_1 114, task8_2 296, task8_3 257 (the 256 in the pause note plus one local pause record); sizes 3.0 / 7.7 / 3.9 / 16 / 17 MB |
| Size | no file > 2 MB (5 files > 1 MB); `task8_3/runs` is 12 MB |
| Secrets | none: a pattern scan for keys, tokens, passwords and private-key headers found only the word "tokens" in a PGM parser and the `gh` row in the tooling inventory. The only e-mail address is the repo-local git identity `baturalpoz2606@gmail.com` in `package.xml`, `setup.py` and the saved diff patches |
| Binaries | text/JSON/gz dominate. 144 `.gz` are per-run copies, 8 `.pgm` maps, 6 `.pyc` (2 each in task8_1, task8_2, task8_3; gitignored via `__pycache__/`), 1 `.so` and 1 `.c` in `task6_2/tools` (existing, tracked state unchanged) and `task8_1/plugin_probe/probe.cpp`. No other binary |
| Copied pytest temp dirs | `task8_3/suite/pytest_tmp_run1` and `_run2`, 1.9 MB and 118 files each. They contain **no symlinks** (the Task 8.2 `*current` links were not copied) |
| Dangling symlinks | 51 in `results/task6_2` and 46 in `results/task8_2/suite/pytest_tmp_run*` (absolute `/tmp/pytest-of-<user>/…` targets). **All 97 are matched by `.gitignore`.** The pause note listed 17 and "only task6_2". That was incomplete. None in `task8_3` |
| Duplicates | 30 byte-identical duplicate groups across `results/` (per-run records and copies; kept as evidence, no deduplication). No duplicate large file inside `task8_3` |
| Absolute paths (`/home/<user>`) | in logs and JSON only: task7 30, task8 115, task8_1 42, task8_2 118, task8_3 115 files. None in `src/`, `docs/` or `.gitignore`. The evidence is not relocatable without a path rewrite; it is kept unmodified, so provenance stays intact. Published copies use the `/home/user` placeholder ([publication record](PUBLICATION.md) §5) |
| Build discovery under `results/` | `results/COLCON_IGNORE` exists, and `colcon list` finds only `rar_gz_watchdog` and `rar_sim_bringup`. No further file is needed |

**Provenance of the two hygiene files (checked, no new change made).** `.gitignore` (3 added lines, Task 8.2
`*current` links) and `results/COLCON_IGNORE` both carry mtime 2026-10-20 15:01:06. That is after the pre-registration
freeze hash (14:59:26) and during the G4 contact controls, **before** every Stage D navigation run (first at 15:02) and
both suites. They lie outside the 56-file source fingerprint, so they are **not** among the "tested source" files. They
are infrastructure, not experiment inputs. No new post-experiment `COLCON_IGNORE` was added in this resume.

**Pre-registration integrity.**
- Text lines 1–137 of the current `PREREGISTRATION.md` equal the v1b snapshot (`stage_a/PREREGISTRATION_v1b.md`, hash
  `97dd…`; a blank line aside). Criteria were not edited after the v1 freeze.
- `stage_a/prereg_hash_log.txt` holds 5 hashes (14:53:18, 14:53:23, 14:59:26, 15:25:05, 15:48:09). The current file is a
  later version of the 14:59 one (hash `b7bd…`, listed in `runs/frozen_sha256.txt`), which is why that one entry reports
  FAILED on re-check. This is expected, since outcome notes were appended.
- Limit: the 14:59:26 file content is not stored separately, so the claim that outcome note 1 existed then (K3 was
  measured at 14:57:34 and the first contact control ran at 15:00:21) is consistent with the file mtimes but not
  provable from stored content.
- The hash log records no hash between 14:59 and 15:25, so the "before any navigation run" wording of outcome note 1
  rests on those mtimes.

## 10. Third review pass (read-only; 2026-10-21)

The full, unedited report of this review is a local-only record and is not published. The two earlier specialist audits
(the safety and Nav2/lifecycle review passes) have **no stored output**; only their addressed findings are in outcome
note 3 (reviewer finding M6, accepted as a provenance gap).

**Verdicts (reviewer):**

| Question | Verdict |
|---|---|
| (A) Scientific acceptance of 0.30 m | **REJECT** (not accepted; not shown unsafe) |
| (B) Task 8.3 as an honest negative / inconclusive investigation | APPROVE-WITH-CONDITIONS (M1, M2, M4, M5) |
| (C) Limited research checkpoint commit | APPROVE-WITH-CONDITIONS (explicit user authorization; wording; fixes below) |

No critical finding. The reviewer found no fabricated number; every document number it spot-checked matched the JSON.

**Objections and how they were handled (no source change; no experiment rerun):**

| Finding | Handling |
|---|---|
| M1: outcome notes were written after the runs; the live file's hash was constant (`b7bd…`) from 14:59 to 15:25 | **Partly confirmed.** Every run JSON records `prereg_sha256` `b7bd35f8…`, the file changed first at 15:25:05, and G4 started 15:00:07. So notes 2 and 3 are retrospective write-ups. Note 1 may already be inside the `b7bd…` file (K3 was measured at 14:57:34), but the content of that file is not stored, so its timing **cannot be proven**. The reviewer's description of `b7bd…` as "the v1b snapshot" is incorrect: v1b is `97da…`, and `b7bd…` differs from it. **Read notes 1–3 as retrospective.** The criteria (lines 1–137) equal the v1b snapshot, and the v1 snapshots are the pre-registration of record. `PREREGISTRATION.md` and its hash log were not edited again. |
| M2: the `unmapped` "binding constraint / safe refusal" is over-claimed | **Accepted.** § 3 and § 5 relabelled (aborted, no contact in one run; hypothesised mechanism). The collision monitor never acted. |
| M3: the G4 box failures do not speak to box geometry either way | **Accepted** (consistent with § 2). `footprint_box_clearance` clamps to 0, so penetration is invisible; the corner plateau cannot discriminate contact from a free graze. |
| M4: no navigation run came closer than 0.123 m to a pillar (gaps ≥ 0.203 m); G2w/G2c replicate the Task 8.2 0.30 row | **Accepted.** The safety advantage of 0.30 over 0.27 is **proposed (modeled), not tested**. NS1–NS4 "pass" means "no contact at the 0.12 m scale". G3 does not separate 0.27 from 0.30. |
| M5: stale statements | `docs/NAV2_BRINGUP.md` updated (docs only). **Not changed, on purpose:** the YAML comments (`nav2_params.yaml:217,255`) and the `test_nav2_task8.py:109-113` constant (`west gap > 2R + 0.2` encodes the wrong design belief), because any `src/` edit changes the source fingerprint `a5d965e09e76` and would invalidate the "final source" claims. Open item for the next task. |
| M6: unit-test log (131 passed, 27 skipped) not stored; no tests for the new evidence scripts or the two new scenarios beyond generic parametrization | **Accepted as unverified.** The 131/27 figure rests on the pause record only. |

**Minor items (verified by the reviewer from the data, recorded here):**
- K3: the circumscribed radius 0.31414214 m is exactly 0.30 + 0.01·√2. The measured inscribed value is 0.303975 m. The
  behaviour-server collision checks use the full 0.314 m polygon, plausibly relevant to the `unmapped` "Collision Ahead"
  exits (**hypothesis**).
- `NS1–NS4 pass in all 20 runs`: for `t83_cm`, NS2 and NS4 are null and the aggregate treats null as pass, so the
  effective count is 19 for those two criteria.
- NS4 for TS2 is weaker than stated (`t_result` is the harness cancel plus 2 s of spin); P4 covers it.
- The "moving / stopped" watchdog-timeout classification is knife-edge at the 0.01 m/s threshold (`around_1` and
  `start2_1` both 0.693 s, classed differently). Every timeout followed a zero last input, so there is no safety effect.
- The § 7 run 1 phrase "all functional and stamp checks passed" ignores two info-level legacy values
  (`scan_stamp_lag_prereg_0p05` 0.057 s, `imu_stamp_not_ahead_of_clock_strict` false).
- The shutdown-anomaly list omits `t83_rotate` and `t83_heldout_2` (hang diagnostics captured; stop times 4.43 s and
  4.37 s, `shutdown_ok` true) and the immobile control's N1 failure (by construction: smoother bounds 0).
- `select_heldout.py:2` cites prereg "§6" (wrong section). The held-out draw requires ≥ 0.45 m clearance, so held-outs
  are easy by construction. `manifest_reverify.txt` is a one-line summary, not raw `sha256sum` output.

**Not verifiable by the reviewer (read-only), and by this resume only where stated in § 9:** hash recomputation (done
here for the 736-file manifest, `configs/SHA256SUMS` and `runs/frozen_sha256.txt`, see § 9), the cause of the gz SIGKILL
escalations, whether the box contact in G4 was physical, and whether the live `unmapped` costmap blocked the bottleneck.

**Checkpoint conditions (reviewer § C), none of which is performed:** explicit user authorization; no push, tag or
merge; confirm the repo-local identity; wording such as "Research checkpoint: Tasks 7–8.3 evidence;
0.30 m footprint NOT ACCEPTED (pre-registered rule failed); full suite not green" (never "validated", "safe refusal" or
"passing"); prefer separate commits for Tasks 7–8.2 and 8.3; exclude `__pycache__`/`.pyc`, the ignored `*current` links
and the local pause record; keep evidence frozen; whether to revert the package default to 0.27 is a user decision.

## 11. Research-checkpoint preparation (2026-10-21; documentation and evidence records only)

This section was added while preparing one **research checkpoint** of Tasks 7–8.3. The checkpoint is **not** Week 2
completion, not a completed navigation or safety milestone, and **not** a validation of 0.30 m. Task 8.3 was accepted at the following review step
as an honest negative research investigation. No `src/` file, parameter, experiment or footprint value was changed after
the tested fingerprint `a5d965e09e76`; the only post-experiment changes are in `docs/` and the new
`results/task8_3/review/` records, none of which belong to the fingerprinted source (`src/`, 56 files).

**Standing statements for this checkpoint**
- 0.30 m: **NOT ACCEPTED** by its pre-registered rule. It is an experimental configuration, not a proven safe default,
  and it was not demonstrated unsafe under the tested conditions.
- K3 (prediction 0.31 m, measured 0.3141 m) and G4 (box-contact validation, 2 of 5 cases) **failed**.
- `unmapped` was ABORTED by the behavior tree after 21 recoveries. No contact was observed in that one run, but
  navigation liveness failed.
- The wall and box-corner advantage of 0.30 over 0.27 is **modeled**, not validated by physical contact tests.
- The map/world transformation is unresolved (§ 8).
- Full suites: run 1 **190 of 191 passed** (1 failure); run 2 **189 of 191 passed** (2 failures). All three are gz
  shutdown escalations to SIGKILL. The causes are unresolved. Neither run is green.
- Historical failed gates stay failed (§ 8). Waypoint missions and mission logging are **not started**.

**Stale-source findings (inspected, not changed)**
- `test_nav2_task8.py:109-113` uses `nc.NAV2_ROBOT_RADIUS` (0.30) and asserts `east gap (0.45 m) < 2R` and
  `west gap (0.825 m) > 2R + 0.2` (0.80 m). It executes and passes at 0.30 (25 mm of slack); it is part of the
  131 passed unit tests. It checks the *scenario geometry in continuous space*, not that the robot can traverse the
  gap, so it is not an executable inconsistency. Its inline comment still carries the design premise that the west gap
  is comfortably passable, which the `unmapped` abort (hypothesis in § 3) puts in doubt. Open item: revisit with the
  next scenario redesign.
- `test_nav2_task8.py:126` (`_setup`) feeds a synthetic 0.25/0.27 footprint into the O7 gate. The gate checks only the
  collision-rectangle margin, so the fixture is independent of the configured radius.
- `nav2_params.yaml:217,255` (comment text) says "user-selected 0.30" without the acceptance status. The values are
  correct. A comment edit would change the source fingerprint, so it was **not** made; this section and § 5 carry the
  status.
- Verdict: no substantive testing inconsistency and no checkpoint blocker. Any future change to these `src/` lines
  needs its own fingerprint and the affected unit tests rerun (about 75 s, unit-only).

**Unit tests at the tested fingerprint.** The Task 8.3 unit-test result (131 passed, 27 skipped) had no stored log. It
was reproduced on 2026-10-21 at fingerprint `a5d965e09e76` with `RAR_SKIP_SIM=1`: **131 passed, 27 skipped** in 75 s
(`results/task8_3/review/unit_tests_checkpoint_prep_2026-10-21.txt`). This is a rerun, not the original record.

**Evidence limitations that stay**
- Raw outputs of the internal review passes (safety, Nav2 lifecycle and verification) for Tasks 8–8.3 were **not stored**; only the summaries in `docs/NAV2_TASK8.md` § 10,
  the Task 8.2/8.3 outcome notes and § 10 above exist. The one stored review record is the § 10 report
  (local-only, not published). Nothing was reconstructed.
- `PREREGISTRATION.md` outcome notes 1–3 are retrospective write-ups (§ 10, M1). `manifest_reverify.txt` is a one-line
  summary.
- The machine hostname and a private WSL address appear in logs and JSON, as
  they already do in earlier tracked evidence; the evidence is not rewritten.
- A local pause record in `results/task8_3/` is ephemeral (its "Remaining" list is superseded by this document);
  it stays on disk and is **not** part of the checkpoint.

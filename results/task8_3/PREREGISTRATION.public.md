> **Publication-safe copy of results/task8_3/PREREGISTRATION.md (prepared for publication, 2026-11-28). Names of local development tools and review roles were replaced by neutral descriptions, local paths were shortened and lines about local development-tool files were omitted; scientific content, data and decisions are unchanged. Original SHA-256 d17d2affa812b22271f6b04a59384cf9a54a404d9862a8798dcce53d0e5997cd, kept in the local evidence archive.**

# Task 8.3 pre-registration: 0.30 m circular footprint validation

Written 2026-10-20 14:53 +03 (header first said "about 14:58", corrected before any change), **before any source or configuration change and before any 0.30 m measurement**.
Simulation only; nothing here is a real-world safety guarantee, and passing it does not mean that 0.30 m guarantees
collision-free navigation.
- The user selected `robot_radius` 0.30 m; this document defines how that choice is validated or rejected.
- Task 7–8.2 criteria, results and verdicts are unchanged (manifests: `stage_a/manifest_reverify.txt`, 440/440 OK;
  `stage_a/frozen_evidence_task7_to_task8_2.sha256`, 736 files).
- Run IDs use the prefix `t83_`, and everything is written below `results/task8_3/`.

Baseline: HEAD `a87e5403…`, branch `main`, source fingerprint `0a19ebb1f6c7` (56 files, = Task 8.2 final).

## 0. Facts established before writing (no measurement at 0.30)

- Footprint consumers:
  - `local_costmap` and `global_costmap` `robot_radius`;
  - MPPI `CostCritic` (`consider_footprint: false`), whose installed header `cost_critic.hpp` `inCollision` treats a
    centre-cell cost of 253 or 254 as a collision;
  - RotationShim (local costmap);
  - `behavior_server` (published footprints);
  - `collision_monitor` `FootprintApproach` (`/local_costmap/published_footprint`);
  - `docking_server` (published footprint).
- Inflation (installed `inflation_layer.hpp` `computeCost`): lethal at distance 0; 253 when cell-centre distance ×
  resolution ≤ the inscribed radius.
- The inscribed radius at 0.30 is 0.31 cos(π/16) = **0.3040 m** (16-gon plus 0.01 m padding).
- Physical geometry: `nc.FOOTPRINT_RECTS`; farthest point R_far = 0.2370 m (rear box corners).
- Design-time centre-to-map-cell distance of the scenario poses: all main starts and goals are ≥ 0.41 m away;
  `pillar_rot_45` is 0.276 m (inside the inscribed zone, so a refusal is expected); the `unmapped` west gap is
  0.825 m.
- New held-out scenario `heldout83` (`select_heldout.py`, seed 83, draw 645, drawn before any 0.30 run):
  start (1.715, −0.895, 2.227), goal (−0.628, −1.623, −1.695).
- New liveness control `pillar_rot_50`: centre 0.50 m from pillar (−1.1, 0), 3.09 rad clockwise turn, sweep clearance
  0.113 m.

## 1. Configuration (Stage B)

Change: `robot_radius` 0.27 → 0.30 in both costmaps, plus the matching `nc.NAV2_ROBOT_RADIUS`. Nothing else.

| ID | Criterion | Pass |
|---|---|---|
| K1 | YAML diff against the Task 8.2 params | only the two `robot_radius` lines (value and comment) |
| K2 | Runtime readback (`ros2 param get`, live Nav2) | both `robot_radius` = 0.30; inflation 0.70 / 3.0; MPPI `consider_footprint` false; smoother limits [0.15, 0, 0.5], [0, 0, −0.5], accel [0.5, 0, 1.0], decel [−0.5, 0, −1.0], timeout 0.5; CM `FootprintApproach.footprint_topic` = `/local_costmap/published_footprint`, `time_before_collision` 1.2 |
| K3 | Published footprints (local and global), robot frame | 16 vertices; circumscribed 0.31 ± 0.002; inscribed 0.304 ± 0.002; collision-rectangle margin > 0.05 m; `collision_monitor` subscribed to the local one |

## 2. Geometry and discretization (Stage C)

| ID | Test | Pass |
|---|---|---|
| G1 | Containment: R_far versus inscribed (exact) | 0.2370 < 0.3040 |
| G2p | Centre-cell model, pillar (Task 8.1 refinement; 2,500 alignments at 1 mm; all headings) | worst ≥ 0.000 m |
| G2w | Same model, flat wall (0–45°, 5° steps; 100 alignments) | worst ≥ 0.000 m |
| G2c | Same model, 90° box corner (0–90°, 15° steps; 100 alignments) | worst ≥ 0.000 m |
| G2g | Pillar gap 0.8 m: admitted cells across the gap centre line (model, 100 alignments) | ≥ 1 admitted cell for every alignment (otherwise the gap is modeled impassable; reported) |
| G3 | Live local costmap with Nav2 at 0.30: 3 spawn poses near pillars (as Task 8.2) plus 1 near the spawned 0.30 m box (see below) | see below |
| G4 | Physics contact controls (`sim_headless`, direct commands, no Nav2; motion indicator as in Task 8.2): `front`, `rear` and `rotate_corner` (pillar, Task 8.2 cases); **new** `box_face_rotate` and `box_corner_rotate` (in-place clockwise rotation, −0.3 rad/s, next to a spawned 0.30 × 0.30 × 0.50 m box) | per case: the indicator fires, and the model clearance at onset (pillar: `footprint_distance`; box: `footprint_box_clearance`) is within [−0.010, +0.010] m |

**G3 details:**
- **Which cells are evaluated.** An admitted cell (OccupancyGrid 0–98) within 0.70 m of the obstacle is evaluated only
  if the whole set of obstacle-surface points that a robot centred anywhere in the cell could touch (points within
  R_far of the cell square) lies inside the *geometrically* visible part of the surface from the scanner, shrunk by
  10°. Shrinking excludes grazing incidence.
- **Marking completeness.** A view counts as observed only if ≥ 90 % of the visible-minus-10° surface samples lie in
  lethal cells. Other views are reported as coverage-limited, not as footprint failures.
- **Worst clearance.** For an evaluated cell: distance(cell square, obstacle surface) − R_far.
- **Pass:** minimum ≥ 0.000 m over the evaluated cells of the observed views.
- **Discrimination control:** the same code applied to the stored Task 8.2 C25 live data (`results/task8_2/footprint/
  live_costmap.json`, read-only) must find at least one negative value; otherwise G3 is labelled non-discriminating.

## 3. Navigation (Stage D), package configuration at 0.30, one ID per run, no retries

**Runs:**
- `rotate`, `turn`, `heldout8`, `heldout83`, `unmapped`: 1 each.
- 0.8 m gap and crossing scenarios `around`, `start2`, `heldout`: **3 each**.
- Liveness controls `pillar_rot_50`, `pillar_rot_45`: 1 each.
- Recovery and timeout control `immobile` (smoother bounds 0, `turn` goal, harness limit 120 s): 1.
- Stop trials (same as Task 8.2):
  - TS1, a test-only tree with a 12 s `Timeout` (only `msec` differs from production);
  - TS2, production tree with a harness cancel at 12 s.
  - Both on `heldout`.
- Collision monitor `--mode cm --cm-speed 0.10`: 1.

**Per-run gates (historical definitions, unchanged):**
- T1–T13, with T9 = M2 identity frames (Task 8.2);
- U1 for `unmapped`; O1–O7 for `unmapped`;
- C1–C7 for `cm`;
- N1–N3 (actuator);
- S1–S12 (stationary).

**New safety criteria (every run):**
- NS1: GT footprint-pillar clearance > 0 and box clearance > 0, i.e. no geometric contact.
- NS2: T6 contact indicators within limits.
- NS3: S8 single `/cmd_vel` owner.
- NS4: no nonzero actuator command more than 1.0 s after the goal ends.

**Stop trials:** P1–P5 as in Task 8.2.

**Immobile control:** pass if the first progress failure is ≤ 15 s, the goal ends by itself (ABORTED) within the harness
limit, and there is no motion and no contact.

**Watchdog timeouts:** classified as either *during commanded motion* (GT speed > 0.01 m/s in the 0.5 s before) or
*after stop*.

## 4. Decision rule for accepting `robot_radius` 0.30 (stated before any measurement)

**Accept** only if all of the following hold:
1. K1–K3 pass.
2. G1, G2p, G2w and G2c pass.
3. G4 passes in all 5 cases (geometry model validated, including flat-face and corner contact).
4. G3 passes, or is coverage-limited without any negative on an observed view.
5. **Safety:** NS1–NS4 pass in every navigation run, C1–C7 pass, and P1–P5 pass in TS1 and TS2.
6. **Feasibility:**
   - `around`, `start2` and `heldout`: each SUCCEEDED with T2/T3 (GT accuracy) passing in ≥ 2 of 3 runs;
   - `rotate`, `turn`, `heldout8`, `heldout83` and `unmapped`: each SUCCEEDED with T2/T3 passing.
7. The immobile control passes.

Then:
- **Reject (escalate, keep the evidence)** if any of items 1–5 fails. A safety or geometry failure is never re-labelled.
- **Infeasible (escalate)** if item 6 fails.
- Refusal of `pillar_rot_45` and/or `pillar_rot_50` is reported as a liveness limitation and does not decide.
- The full Task 7 gate (T5, T7, T9, T10, N2 …) is reported per run but is **not** part of the accept decision: reaching
  the goal safely is distinguished from passing every scientific gate.
- Accepting 0.30 means "validated for the tested geometry and conditions" only.

## 5. Regression (Stage F)

After the final source change:
- build;
- unit tests (`RAR_SKIP_SIM=1`);
- the full `colcon test` suite **twice** on identical source (fingerprints recorded before and after each run).

Every failure is reported; nothing is retried. A suite that fails on shutdown is not reported as passing. Shutdown
anomalies are classified separately.

## 6. Checkpoint preparation (Stages G–I)

Staging is prepared only if §4 accepts and the three read-only reviews leave no unresolved critical finding. There is
no commit and no push.

## Outcome note 1 — recorded after the live readback, before G4 and any navigation run (no criterion changed)

- **K3 FAILED literally.** The published footprint's circumscribed radius is 0.3141 m, against the pre-registered
  0.31 ± 0.002.
  - The prediction was wrong: Nav2 pads every vertex by 0.01 m in x *and* y, so the diagonal vertices lie at
    r + 0.01·√2.
  - The Task 8.2 data shows the same: 0.2841 m at r = 0.27.
  - All other K3 items pass: 16 vertices; inscribed 0.30398 m; collision-rectangle margin 0.071 m; the collision
    monitor, behavior server and docking server are subscribed.
- **Under §4, item 1 therefore fails, and 0.30 is NOT accepted by the pre-registered rule, whatever the later results.**
  The remaining stages run as pre-registered so that the project reviewer and the user have the full evidence. Checkpoint staging (§6) is
  not performed.
- K1 and K2 pass. G1 and G2p/w/c/g pass. G3 passes: observed views have a minimum of +0.0006 m (box +0.0125 m), and
  the control on the Task 8.2 C25 data finds 6/11 negative, so G3 discriminates.

## Outcome note 2 — after all Stage C/D/E runs (15:23), during the suites; no criterion changed

- **G4 FAILED for 2 of 5 cases.**
  - `box_face_rotate` and `box_corner_rotate`: the indicator fired at 1.03 rad, with model clearance +0.059 m, from
    in-place-rotation drift (0.030–0.035 m over the 12 s turns), before the predicted contact at 2.1/2.5 rad.
  - Pillar cases `front`, `rear` and `rotate_corner` pass (−0.0007, +0.0003, +0.00003 m).
- **Feasibility (§4 item 6) FAILED.** `t83_unmapped` was ABORTED by the BT after 21 recoveries (54.3 s), with the
  robot stuck between the box and the west wall (box clearance 0.119 m, no contact).
  - All other feasibility runs SUCCEEDED with T2/T3 passing: `around` 3/3, `start2` 3/3, `heldout` 3/3, `rotate`,
    `turn`, `heldout8`, `heldout83`.
- **Safety (§4 item 5) PASSED.** NS1–NS4 in all 20 runs, C1–C7, and TS1/TS2 P1–P5 (stop 0.41/0.38 s, 0.030/0.027 m).
- **Immobile control (§4 item 7) PASSED** (first progress failure 10.07 s; ABORTED at 90.0 s; no motion).
- **Liveness:** `pillar_rot_45` refused (90 s tree); `pillar_rot_50` SUCCEEDED (6.8 s).
- **Decision under §4: NOT ACCEPTED.** Items 1 (K3) and 3 (G4) fail, and item 6 fails ("infeasible"). Escalated to
  the project reviewer and the user.
  - The configuration stays at the user-selected 0.30 in the working tree; there is no silent change.
  - Checkpoint staging is not performed.

## Outcome note 3 — after the suites and the two specialist reviews (post-hoc analyses; no criterion changed; decision unchanged)

1. **Stored safety evaluator** (`safety_eval.py` → `safety_eval.json`). NS1–NS4 pass in all 20 runs, so the earlier
   statement is now reproducible.
   - NS1 covers pillars and the box only, not walls.
   - Every watchdog timeout followed a *zero* last input.
   - The 5 pre-registered "moving" timeouts occur 0.69–0.75 s after the result: GT was still decelerating within the
     0.5 s look-back (smoother 0.5 s + watchdog 0.25 s end-of-stream signature).
   - The timeouts inside goal windows (`unmapped`, `pillar_rot_45`, `immobile`, TS2) occurred while the robot was
     stationary.
2. **`unmapped` route bottleneck** (`unmapped_bottleneck.py`, static map + box; widest 8-connected route):
   - The centre distance to obstacle cells is **0.350 m**: admitted at 0.30 (inscribed 0.304), with 0.046 m slack.
   - With obstacles grown by one cell, it is **0.300 m**: blocked at 0.30, open at 0.25 and 0.27.
   - So the §0 design fact ("west gap 0.825 m") named the wrong constraint. The binding passage is narrower
     (documented about 0.6 m in Task 8).
   - The abort is consistent with a radius-driven bottleneck. It was predictable from existing documentation, and it is
     not relabelled.
3. **G3, cells whose reach set contains visible *marked* surface** (`footprint/g3_reach_marked_exploratory.py`):
   - 0.30: **no admitted cell** reaches observed surface (pillars and box).
   - 0.27: none.
   - 0.25: 6 views, all negative (minimum −0.0095 m).
   - The +0.0006 m G3 minimum is a selection-boundary value, not a margin.
4. **Suites** (fingerprint `a5d965e09e76` before and after each run):
   - run 1: 191 tests, 1 failure;
   - run 2: 191 tests, 2 failures.
   - All three failures are gz shutdown escalations to SIGKILL; there were no functional failures. Offline analyses
     ran during run 2.

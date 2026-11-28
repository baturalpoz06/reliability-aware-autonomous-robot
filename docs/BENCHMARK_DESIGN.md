# Task 12A: Comparative Benchmark Design and Preregistration (DRAFT)

**Task 12B update (2026-11-26):** real-stream fault injection, a revised matrix and the shared harness are in §§10–13.
They supersede §3 (the scenario matrix) and §6 (the budget). The isolated `/rar_fault/*` scenarios are kept only as the
diagnostic-mechanism category (D1).

Status: **draft for external technical review**. Nothing here has been run in simulation. Every number below that is
not cited as measured evidence is a proposal. The benchmark harness does not exist yet (Task 12B). Only the stop/halt
scorer (§5) is implemented and unit-tested offline.

Inputs: Task 11B.1 (`results/task11b_1_r3/RESULTS.md`) and Task 11B.2 (`results/task11b_2/RESULTS.md`), accepted for
benchmark design with their qualifications. Nav2 outcomes at `robot_radius` 0.30: `docs/NAV2_TASK8_3.md`.

## 1. Question and architecture

**Question.** On this simulated robot, how does reliability-aware enforcement (sensor health monitor, safety supervisor,
velocity limiter) change the response to declared sensor faults, and what does it cost in clean navigation, compared
with the same Nav2 stack without enforcement?

**Arms.**

| Arm | Launch | Command chain |
| --- | --- | --- |
| B (baseline) | `nav2_headless.launch.py` | smoother → `/cmd_vel_smoothed` → Collision Monitor → `/cmd_vel` → bridge → watchdog → DiffDrive |
| P (proposed) | `nav2_enforced.launch.py` (`start_reliability_nodes:=true`) | smoother → `/cmd_vel_smoothed` → **limiter** → `/cmd_vel_limited` → Collision Monitor → `/cmd_vel` → … |

`nav2_enforced.launch.py` with `start_reliability_nodes:=false` is **not** a valid baseline. The Collision Monitor would
then wait for `/cmd_vel_limited` and the robot would never move.

**Trial unit.** One Gazebo session is one run: one arm, one scenario, one mission and one replicate. Each run follows the
same steps: fresh launch, readiness and graph gates, one `NavigateToPose` goal, a fault schedule set by a progress
trigger, mission end, then a bounded stop. Runs execute one at a time (host memory, §6) and each run gets a unique
`ROS_DOMAIN_ID`.

**Harness (Task 12B, proposed).** One entry point is shared by both arms:
`rar_benchmark run --arm B|P --scenario C0..C5 --mission M1|M2 --rep k --run-id <id>`. It reuses existing pieces:
- the Task 11B recorder (`enforcement_validation.py`: twist chain, decisions, limiter status, watchdog status, resources);
- the `fault_relay.py` gate-file relays;
- the ground-truth (GT) and footprint-clearance functions in `nav2_checks.py`;
- the stop and teardown handling in `SimSession`.

**Injection path (decisive design fact).** The implemented fault mechanisms publish only on `/rar_fault/*`. Nav2, the
costmaps and the Collision Monitor keep the live `/scan`, `/odom` and TF. Nav2 does not use the IMU at all: no
`nav2_params.yaml` entry reads `/imu`. Consequences:
- An injected fault changes **only what the reliability layer believes**. Arm B's navigation is physically unaffected.
- The benchmark can therefore measure (a) the proposed layer's detection and response, (b) its cost, and (c) fault
  exposure. Fault exposure is how far each arm drives while the evidence stream is declared faulted.
- It **cannot** show that enforcement prevents a collision or other harm, because neither arm's real perception is
  degraded. That needs shared-path injection, where Nav2 and the Collision Monitor consume the faulted stream. This is
  not implemented, would change the simulation and launch environment, and is listed only as a future option (S4).

## 2. Verified configuration differences (from source, 2026-11-26)

| Item | B | P | Equal? |
| --- | --- | --- | --- |
| Nav2 params, map, BT (`…_timeout.xml`, 90 s wall), `robot_radius` 0.30, `PoseProgressChecker` (0.5 m / 0.5 rad / 10 s) | shipped defaults | same: `nav2_enforced` includes `nav2_headless` and passes only `x_pose, y_pose, yaw, log_level`; `map`, `params_file`, `ground_truth` stay at their defaults | yes |
| Velocity smoother bounds | `max_velocity [0.15, 0, 0.5]`, `min_velocity [0, 0, -0.5]` | same | yes |
| Collision Monitor (FootprintApproach, `/scan`) | input `/cmd_vel_smoothed` | input `/cmd_vel_limited` (node-targeted remap, the only remap) | config yes, input differs |
| Actuator watchdog (0.25 s sim, `/cmd_vel_guarded`), robot model, world | default | default | yes |
| Reliability nodes | none | monitor, supervisor (`mode shadow`), limiter | **differs (the treatment)** |
| Monitored IMU / odometry topics | n/a | `/rar_fault/imu`, `/rar_fault/odom` (launch args) | n/a |
| Fault relays `rar_fault_relay_{imu,odom}` | **run, same gate schedule, no subscriber** | run, same gate schedule | yes (matched injection load) |
| Recorder, GT, resource sampler | same harness code | same | yes |

The NORMAL envelope (0.15 m/s, 0.5 rad/s) equals the smoother and MPPI limits (`vx_max 0.15`, `wz_max 0.5`), so in clean
operation the limiter is expected to be transparent. This is *proposed*, not measured. C0 measures it: the share of
`/cmd_vel_limited` samples equal to the paired `/cmd_vel_smoothed` sample within 1e-6. The baseline is not weakened. It
keeps the Collision Monitor, watchdog, progress checker and BT recoveries. The relays run in B so that both arms carry
identical injection-process load. P's measured false-stop rate therefore applies to the relay configuration. The
optional S0 checks P with the monitor on the live topics.

## 3. Scenario matrix

**Missions** (start pose and goal from `nav2_checks.SCENARIOS`; succeeded at radius 0.30 in Task 8.3):
- **M1 `heldout`:** 2.8 m across the pillar field. 3/3 succeeded in 37.5 / 39.1 / 46.9 s sim.
- **M2 `heldout83`:** 2.45 m along the south pillar row, seeded held-out. 1/1 succeeded in 36.8 s.

`unmapped` is excluded from the core (aborted at 0.30 in Task 8.3).

**Fault onset trigger (identical code in both arms).** The fault starts at the first GT sample after goal acceptance
that meets both conditions:
- GT path progress ≥ 0.80 m from the start pose;
- GT planar speed ≥ 0.05 m/s for ≥ 0.5 s sim.

This puts onset at a matched place on the route rather than at a matched clock time. The rule extends the 11B.1
movement gate (≥ 0.20 m, ≥ 0.05 m/s). Before onset the arms are nominally identical, so onset location and pre-fault
state are comparable. If the trigger is not met within 40 s sim of acceptance, the run is a *pre-fault failure* (§4.4).

Durations and schedules are in sim seconds from onset. Relays switch by gate file. The harness records the wall and
sim time of each gate edge, and the relay's own first and last faulted reception (`first_fault_mono` /
`last_fault_mono`).

| ID | Core scenario | Mechanism | Schedule | Severity (§5) | Basis |
| --- | --- | --- | --- | --- | --- |
| C0 | Clean navigation | relays pass-through | none | – | – |
| C1 | Odometry loss, then sensor recovery during navigation | odom relay `drop` | 3.0 s, then cleared; goal stays active | stop | A3 used 1.5 s. 3.0 s ≫ 0.15 s stale threshold and covers B1-type rest (0.86 s wall); stop plus recovery (~2–3 s) ≪ 10 s progress allowance |
| C2 | IMU bias / consistency fault | IMU relay `bias=0.10` | 6.0 s, then cleared | degrade | +0.10 rad/s detected in 0.51–0.55 s (Task 10B, S3); A2 used 0.10 for 4 s |
| C3 | Intermittent odometry loss | odom relay `drop` | 3 cycles of 1.0 s drop / 4.0 s pass | stop (each cycle) | 4.0 s pass > 2.0 s supervisor recovery + ramp, so recovery between cycles is possible but not guaranteed |
| C4 | Permanent odometry loss | odom relay `drop` | from onset until goal result or 15 s after onset, then cancel (same rule in both arms) | stop, `cleared=None` | covers permanent loss without recovery |
| C5 | Reliability-component loss (P only) | SIGKILL of the supervisor, no restart (B2 path) | at onset; same 15 s rule | stop, `cleared=None` | B2 PASS in b09. No baseline counterpart, so single-arm and reported as fail-closed cost, never as a comparison |

**Optional stress** (each needs separate authorization; none is part of the primary analysis):

| ID | Scenario | Status |
| --- | --- | --- |
| S0 | C0 in P with the monitor on the live topics (no relays) | implemented launch path; checks relay effect on the false-stop rate |
| S1 | Isolated LiDAR dropout 3.0 s | needs a `monitored_scan_topic` launch argument (the monitor reads `scan`, and only the IMU and odometry topics are exposed) plus a scan relay: a test-infrastructure change |
| S2 | IMU frozen (`stuck`) 6 s | `sensor_fault_injector.py` supports `stuck`, but the relay does not; a different injection mechanism, so not pooled with C2 |
| S3 | Matched Nav2 component loss: SIGKILL `controller_server` in both arms | implemented failure injection (smoother timeout, watchdog; the deadlocked `lifecycle_manager_navigation` is ended by PID). Null-effect and interference check |
| S4 | Shared-path LiDAR loss near an obstacle (Nav2 and Collision Monitor on the faulted stream) | **not implemented**, changes the simulation environment. The only design that could show harm avoidance; needs a separate decision and a mission that is feasible at 0.30 |
| S5 | C0 under a CPU load generator | false-stop rate under load (open since 11B.2); needs a load tool that requires no package installation |

**Repetitions (core).**

| Cell | Missions | Replicates per mission per arm | Runs |
| --- | --- | --- | --- |
| C0 | M1, M2 | 10 | 40 |
| C1, C2, C3, C4 | M1, M2 | 6 | 4 × 24 = 96 |
| C5 (P only) | M1, M2 | 3 | 6 |
| **Core total** |  |  | **142** |

Run order: a seeded permutation (seed 12) inside blocks of one replicate index. Each block holds every
(scenario, mission, arm) cell once, so slow drift (thermal, host load, clock steps) spreads evenly over the arms. The
replicate index sets the seed recorded with each run. That seed drives only harness randomness. Gazebo and Nav2 thread
timing is not seed-controlled, so runs are matched on scenario parameters, not paired sample by sample.

## 4. Metrics, windows and statistics

### 4.1 Time bases
- **Sim time** (`/clock`): GT kinematics, distances, rest onset, mission time, watchdog, fault schedules.
- **Wall time** is the recorder's `time.monotonic()`, uncalibrated guest time measured about 9 % slow against NTP. It
  is used for decision and limiter latencies (the supervisor and limiter run on wall time), RTF and CPU.
- `CLOCK_REALTIME` steps of the WSL2 host (about +2.9 s every 32 s) are not used as a time base. The number of steps is
  recorded per run.
- Every metric states its time base. Sim and wall values are never subtracted from each other.

### 4.2 Windows
- **Mission window:** goal accepted to goal result (SUCCEEDED / ABORTED / CANCELED) or harness cancel.
- **Fault window:** onset to cleared. For C4 and C5 it runs from onset to mission end.
- **Expected-response window:** onset to cleared + 5.0 s wall (§5). Windows come from the schedule only, so both arms
  get identical windows.
- **Healthy window:** the mission window minus every expected-response window and minus unobserved time.

### 4.3 Outcomes

Primary outcomes, preregistered with a direction:

| ID | Outcome | Definition | Denominator / unit | Hypothesis |
| --- | --- | --- | --- | --- |
| P1 | Fault-exposed travel | GT path length during [onset, onset + 3.0 s sim] (C1, C3 first cycle, C4) | per run, metres | P < B (B is expected to keep moving at about 0.13 m/s, about 0.4 m) |
| P2 | Clean mission-time overhead | median of P / median of B completion time in sim (C0, per mission, successful runs) | runs | non-inferiority: upper 95 % CI of the ratio ≤ 1.05 |
| P3 | False-stop rate | `false_stop` episodes (§5) per healthy observed minute, P arm, all scenarios pooled | episodes / healthy-minute; also runs with ≥ 1 / evaluable runs | reported with an exact Poisson 95 % upper bound. B is structurally 0 |

Secondary outcomes, descriptive with CIs:

| Metric | Definition | Time base | Notes |
| --- | --- | --- | --- |
| Goal success rate | SUCCEEDED / valid runs, per cell | – | C4 and C5: not a success metric (cancel by design); report "mission continued" |
| Collision rate | runs with min footprint clearance ≤ 0.00 m / valid runs | sim | geometric proxy (`footprint_pillar_clearance`, `footprint_map_clearance`). Flat-face and box contact are not physics-validated (Task 8.3 G4 3/5); report a near-contact count ≤ 0.03 m separately |
| Min obstacle clearance | min over the mission window of footprint clearance to pillars and map | sim | per run; distribution per cell |
| Detection latency (P) | onset → first decision with the expected state (STOP_REQUIRED, or DEGRADED for C2) | wall | onset = relay `first_fault_mono`; gate-edge latency reported too |
| Stopping time | onset → GT rest onset (speed ≤ 0.01 m/s and \|ω\| ≤ 0.02 rad/s for ≥ 0.2 s) | sim | B usually has no rest: censored, reported as "no stop within window" |
| Stopping distance | GT path length onset → rest onset; also decision → rest | sim | same censoring |
| Recovery time | cleared → first NORMAL decision (P), and cleared → GT speed ≥ 0.05 m/s with goal active (both arms) | wall / sim | censored at mission end |
| False-stop duration | sum of `false_stop` episode durations; `over_response` and `intended_overrun_s` separately | wall | §5 |
| Healthy halts (both arms) | `false_stop` + `cm_stop` + `unattributed_halt` per healthy minute | wall | the arm-equivalent halt metric |
| Mission completion time | accepted → SUCCEEDED | sim | per cell; plus Nav2 recoveries, replans, path length |
| Navigation overhead | completion-time ratio, path-length ratio, mean speed, BT recoveries (C0) | sim | – |
| Limiter transparency (P, C0) | share of NORMAL-span samples with limited = smoothed | – | expected about 1.0 |
| CPU / memory overhead | per-process CPU-s per sim-s and RSS (1 Hz `/proc` samples of Nav2, Gazebo, bridge, relays, reliability nodes) plus totals; P − B | wall | guest clock limits absolute CPU-s |
| RTF | Δsim / Δwall over 2 s windows: median and minimum per run | both | validity gate §4.4 |
| Watchdog / CM interventions | watchdog timeout-count increments; CM non-DO_NOTHING intervals | sim / wall | both arms |

### 4.4 Validity, exclusions, failures, missing data

Exclusion criteria are defined before the run and judged on infrastructure only, never on the outcome. A run is
*invalid* when any of these holds:
1. Nav2 is not active within the startup timeout.
2. The graph gate fails: Collision Monitor is not the sole `/cmd_vel` publisher, the protected topics have extra
   publishers, or P lacks exactly one decision publisher.
3. A relay is not the sole `/rar_fault/*` publisher, or relay counts show a gate edge more than 0.2 s wall off schedule.
4. Median RTF < 0.8.
5. The recorder misses more than 10 % of the mission window on any primary stream.
6. Identity check fails (source hash or build differs from the frozen identity).

Invalid runs are reported with their reason and replaced. A cell gets at most 2 replacements; beyond that the cell is
reported as incomplete, never silently filled.

Other failure handling:
- **Pre-fault failure** (trigger not met): a valid run. It counts as a goal failure in the success rate and is
  NOT EVALUABLE for fault metrics.
- **Teardown** (C7 gz hang, limiter hang): this does not invalidate a run whose outcome was recorded before the stop.
  Escalations are counted.
- **Missing data:** a metric whose inputs are missing is NOT EVALUABLE, never zero. Censored times are reported as
  censored. False-stop metrics follow §5. A primary-metric cell with more than 20 % NOT EVALUABLE runs is flagged.
- The historical 11B.1 and 11B.2 verdicts and scorers are not re-scored or changed.

### 4.5 Statistics
- **Independence:** the unit of analysis is the run. Samples inside a run (twist, decision and GT rows) are never
  treated as independent trials. Per-run metrics are aggregated to one value per run first.
- **Continuous outcomes:** per cell, report n, median, IQR, min/max and every raw value. For the B vs P difference,
  report the difference of medians with a stratified bootstrap 95 % percentile CI: 10 000 resamples, seed 12,
  resampling runs within each mission stratum. P2 uses the ratio of medians with the same bootstrap.
- **Proportions:** Clopper–Pearson exact 95 % CI. Example: 20/20 C0 successes give a lower bound of 0.83 per arm.
- **Rates (P3):** total episodes over total healthy observed minutes, with an exact Poisson 95 % CI. If 0 episodes are
  seen in about 25 healthy minutes, the upper bound is about 0.12 /min. This is a bound on this setup, not a guarantee.
  Episodes cluster within runs, so the share of runs with ≥ 1 false stop is also reported with Clopper–Pearson.
- **No significance testing beyond the three primary outcomes.** Secondary results are descriptive. No pooling across
  missions without showing per-mission results.
- **Pilot data** are not pooled into the full benchmark. Amendments after the pilot are written into this document
  and frozen before the full run.

## 5. Corrected benchmark scoring (implemented)

**Defect being corrected.** The r3 scorer's `clean_observations()` reopened the clean span 1.0 s after the first
NORMAL decision following a kill. When a component was killed for good, an in-flight NORMAL decision reopened the span
1.04 s after the kill (b09). The 17 fail-closed `DECISION_STALE` zeros that followed were then counted as
"unexpected". That rule also depends on P's own decisions, so it cannot be applied to B.

**Correction:** `src/rar_sim_bringup/rar_sim_bringup/benchmark_scoring.py` (pure Python, used only by the benchmark).
The r3 scorer (`results/task11b_1_r3/tools/enforcement_analysis_r3.py`) and the historical verdicts are unchanged.

1. Expected-response windows are built from the injection schedule (`FaultEvent` onset/cleared) only. A permanent
   fault (`cleared=None`) stays open to the end of the scored window. Otherwise the window is
   [onset, cleared + `recovery_allowance_s`). The allowance is 5.0 s wall: the supervisor's 2.0 s recovery, sensor
   freshness re-acquisition, the limiter ramp and margin.
2. A *halt* is a demand sample (`/cmd_vel_smoothed` above 0.01 m/s or 0.02 rad/s, present in both arms) whose
   `/cmd_vel` is zero or absent for more than 0.25 s. Its cause is:
   - `enforcement` if `/cmd_vel_limited` (P only) is zero or absent;
   - `collision_monitor` if the Collision Monitor was acting;
   - otherwise `other`.

   Halted samples of one cause less than 0.30 s apart form one episode. Episodes shorter than one sample (the b05 50 ms
   case) still count.
3. Classes, judged by episode start:
   - `intended_stop`: inside a stop window. Time past the window end is reported as `overrun_s`, a slow recovery, not a
     new false stop.
   - `over_response`: an enforcement stop inside a degrade-only window.
   - `false_stop`: an enforcement stop outside every window.
   - `cm_stop`: caused by the Collision Monitor.
   - `unattributed_halt`: anything else.
4. Missing observations are never counted as healthy. Two kinds of gap count as unobserved:
   - a demand-stream gap longer than 0.5 s;
   - a limiter-stream gap longer than 0.5 s with demand present and outside every window.

   If less than 90 % of the healthy exposure is observed, the false-stop outcome is NOT EVALUABLE (`false_stops_per_min`
   is `None`).
5. Arm equivalence: the same definitions apply to both arms. In B the `false_stop` count is 0 by construction
   (`false_stop_structural_zero`). The cross-arm halt comparison uses `healthy_halts_per_min`.

**Focused tests:** `src/rar_sim_bringup/test/test_benchmark_scoring.py`, 16 tests, all passed (`pytest`, 0.19 s). They
cover:
- clean runs in both arms;
- permanent component loss as an intended stop;
- windows independent of P's decisions and identical across arms;
- the b05-type 50 ms false stop;
- a stop during recovery that is intended, and a later stop that is false;
- slow recovery reported as overrun;
- over-response during a degrade fault;
- missing demand that makes the outcome NOT EVALUABLE;
- small gaps excluded from exposure;
- limiter gaps (healthy versus killed limiter);
- an absent final command counting as a halt;
- Collision Monitor stops in both arms;
- the structural baseline zero;
- input validation;
- a **read-only replay of the frozen b09 evidence**: 0 false stops and 7 intended stops, where r3 reported 17
  "unexpected" zeros. Narrowing the supervisor window to the old 1.04 s rule reproduces false stops.

The non-simulation suite gave 401 passed, 27 skipped and 2 failed. Both failures are
`test_manual_motion_ownership.py`, which needs the installed package. With `install/setup.bash` sourced, that file
passes 3/3.

Scorer identity at drafting: `benchmark_scoring.py` sha256 `7c4a8a3db1cde6d6…`, test file `265f9c3ebdcb222b…`. Both are
re-frozen with the harness in Task 12B.

## 6. Budget

Per-run wall time is estimated from measured sessions:
- **Baseline:** Task 8 session spacing was 42 s for `turn` (12 s mission) and 70 s for `heldout` (39 s mission). That
  is about 30 s of overhead, so about 75–85 s per run.
- **Proposed:** Task 11B sessions add graph and identity gates, relays and three nodes, estimated at +20–40 s, so about
  100–125 s.
- **Faults:** up to +15 s (C4, C5). The pooled estimate is about 1.7 min per run.

| Stage | Runs | Expected wall | Contingency |
| --- | --- | --- | --- |
| Task 12B harness implementation and offline tests (no Gazebo) | – | 1.5–3 h active | +2 h |
| Pilot: C0–C4 × B/P on M1 + C5 on M1, 1 replicate | 11 | 20–30 min | debugging up to 2–4 h (harness bugs historically dominated: a04, b05) |
| Full core matrix | 142 | 3.5–4.5 h unattended (batches of about 24 runs) | +0.5–1 h (≤ 10 % replacements, C7 hangs about 1–5 %, bounded by SIGKILL) |
| Optional stress (S0 4, S3 2 × 4, S5 2 × 4; S1 16 if approved) | 20–36 | 35–65 min | +1 h |
| Analysis and report | – | 1–2 h | +1 h |

Resources:
- **Memory:** the host has 7.5 GB RAM with about 2.7 GB available. A session tree used about 1.5–1.7 GB RSS (b09), so
  runs stay one at a time.
- **CPU:** 16 vCPU.
- **Storage:**
  - JSON recorder output: about 2 MB per run (b09 2.1 MB).
  - rosbag2 demo topics: about 10–15 MB per run (estimate, dominated by `/imu` at 200 Hz and `/scan`).
  - Total for the core: about 2 GB. Free disk: 914 GB.
- **Evidence location:** `results/task12/` (new, frozen after each stage).

## 7. Demonstration telemetry (record now, visualize later)

Each run records, with both stamps (wall and sim) where applicable:
- GT pose (`/model/…/pose` or the existing GT stream) at full rate;
- goal pose, acceptance, feedback and result;
- `/plan` (on change);
- `/diagnostics` sensor health (P);
- supervisor decisions (state, reasons, envelope);
- limiter status (reason, factor);
- `/cmd_vel_nav`, `/cmd_vel_smoothed`, `/cmd_vel_limited` (P), `/cmd_vel`, and the guarded actuator command;
- fault gate edges and relay counts;
- kill and restart events;
- `collision_monitor_state`;
- watchdog status;
- resources;
- `/scan` at reduced rate for replay.

Format: the harness JSON series (analysis source of truth), plus a rosbag2 of the same topics for replay in RViz or
Foxglove. All runs share the same world frame (map = world, identity, §8), and onset is a matched route position.
Baseline and proposed runs of one (scenario, mission, replicate) can therefore be aligned on the onset event and shown
side by side. The demo picks the run closest to the cell median. No dashboard or simulation change is made in this
task.

## 8. Limitations (known before execution)

1. **Isolated injection:** B's perception is never degraded. P1 measures exposure, not harm avoided. Showing harm
   avoidance needs S4 (not implemented).
2. **Collisions are likely 0 in both arms:** core missions are on feasible routes with the Collision Monitor active, so
   the collision rate is expected to be uninformative. The clearance proxy is geometric and only partly
   physics-validated.
3. **Unaccepted settings:** `robot_radius` 0.30 is an unaccepted candidate. Localization uses identity frames
   (map = world) with no validated transform.
4. **Clocks:** the guest wall clock is uncalibrated (about 9 % slow). Realtime steps occur. The supervisor's recovery
   timing is wall-based.
5. **Narrow scope:** one host, one world, two missions and small n. Gazebo and Nav2 are nondeterministic. The results
   describe this setup only.
6. **Relay timing:** the relays change P's timing compared with the shipped live-topic default. S0 checks this.
7. **Untested load:** the false-stop rate under load is untested in the core (S5).
8. **Teardown:** gz C7 and the limiter teardown hang are open. They are bounded and do not affect motion.
9. **Comparison scope:** C5 is single-arm, and B's false stops are 0 by construction. Cross-arm halt comparison is
   possible only through `healthy_halts_per_min`.
10. **No real-world claim:** none of this is a real-world safety guarantee. Enforcement stays opt-in.

## 9. Next step

External review of this draft. If accepted, Task 12B (separate authorization) covers:
- implementing the shared harness;
- an offline replay test of the harness and scorer on b09 and a08;
- freezing source, harness and this document (sha256);
- then, under a further authorization, the 11-run pilot.

No Gazebo session has been run for Task 12A.

## 10. Real-stream fault injection (Task 12B, implemented, validated offline)

**Dependencies traced from the installed packages and our params (not assumed).**

| Stream | Publisher (shipped) | Consumers |
| --- | --- | --- |
| `/scan` | `ros_gz_bridge` (nav2_minimal_tb3_sim bridge yaml) | AMCL (`scan_topic`), local and global costmap obstacle layers, Collision Monitor source `scan`, sensor-health monitor |
| `/odom` | `ros_gz_bridge` | controller_server (speed input), bt_navigator (`odom_topic`), sensor-health monitor and consistency check, supervisor. The velocity smoother is `OPEN_LOOP`, so its `odom_topic` is unused |
| `/tf` odom→base_footprint | `ros_gz_bridge` (DiffDrive `tf_topic`) | AMCL, costmaps, controller, and the Collision Monitor (`odom_frame_id`, transform of the source data) |
| `/tf` others | robot_state_publisher (wheel joints), AMCL (map→odom) | not relayed |
| `/imu` | `ros_gz_bridge` | the reliability layer only (Nav2 never reads it) |

**Collision Monitor behaviour (installed Jazzy binary):** when a source is invalid, it logs "Robot to stop due to
invalid source. Either due to data not published yet, or to lack of new data received within the sensor timeout, or if
impossible to transform data to base frame". Our `source_timeout` is 1.0 s. **The baseline therefore already stops when
the LiDAR is lost or the odom TF disappears.** This is expected from the code, not yet observed in this project.

**Arrangement (opt-in, benchmark only).**
1. `launch/nav2_benchmark.launch.py` adds three node-targeted remaps on the bridge only:
   `ros_gz_bridge:/scan|/odom|/tf → /rar_raw/scan|/rar_raw/odom|/rar_raw/tf`. The gz-side topics, `/imu`, `/clock`,
   `/joint_states` and the `/cmd_vel` route are unchanged. It then includes the unchanged `nav2_headless.launch.py`
   (arm B) or `nav2_enforced.launch.py` (arm P).
2. `rar_sim_bringup/stream_relay.py` (one process, node `rar_stream_relay`, both arms) republishes onto the real
   `/scan`, `/odom` and `/tf`. It copies the validated bridge QoS (`fault_relay.relay_qos`, KEEP_LAST 10).
3. Fault modes (`stream_faults.py`, one gate file per group):

   | Group | Mode | Effect |
   | --- | --- | --- |
   | lidar | `drop` | no scans |
   | lidar | `freeze` | last pre-fault scan with fresh stamps |
   | odom | `drop` | no `/odom` and no odom→base_footprint TF |
   | odom | `drop_topic` | no `/odom`; TF kept |
   | odom | `bias=x` | x added to the `/odom` yaw rate |

   An unknown gate value means `drop`.
4. **Equivalence:** both arms run the same launch file, relay, harness code and onset rule. Every navigation and
   reliability consumer reads the same relayed topics, and P's monitor reads the live (relayed) `/scan` and `/odom`.
   The relay hop adds latency equally to both arms. It is a deviation from the shipped default, so clean R0 is measured
   through the relay.
5. **Masking guards** (a healthy duplicate publisher would hide a fault):
   - (a) the relay refuses to start if `/scan` or `/odom` already has a publisher, and counts foreign publishers every
     second;
   - (b) the harness graph gate requires the relay as sole `/scan` and `/odom` publisher, the bridge as sole `/rar_raw/*`
     publisher, the bridge absent from `/tf`, `/tf` publishers ⊆ {relay, robot_state_publisher, AMCL}, and the
     arm-specific command chain;
   - (c) the analysis counts `/scan`, `/odom` and odom→base_footprint receptions inside drop windows (`masking_ok`).

## 11. Revised matrix (supersedes §3 counts)

Categories are reported separately:
- **navigation fault tolerance:** real-stream faults, both arms exposed;
- **diagnostic mechanism:** the isolated D1 scenario, navigation not exposed;
- **component robustness:** K1, proposed only.

| ID | Category | Fault (sim s from onset) | Severity | Runs (per arm per mission, M1+M2) | Runs |
| --- | --- | --- | --- | --- | --- |
| R0 | clean | none | – | 6 | 24 |
| R1 | real | LiDAR drop 3.0 s, recovery during the mission | stop | 4 | 16 |
| R2 | real | odometry source (`/odom` and TF) drop 3.0 s | stop | 4 | 16 |
| R5 | real | `/odom` drop 3.0 s, TF kept (Collision Monitor cannot see it) | stop | 4 | 16 |
| R3 | real | LiDAR 3 × (1 s drop / 4 s present) | stop | 3 | 12 |
| R4 | real | LiDAR drop permanent; cancel at onset + 15 s (both arms) | stop | 3 | 12 |
| *Core* |  |  |  |  | *96* |
| R6 | real, secondary | `/odom` yaw-rate bias +0.10 rad/s for 6 s | degrade | 3 | 12 |
| R7 | real, secondary | LiDAR freeze 6 s (negative control: expected undetected by both arms) | (degrade) | 2 | 8 |
| D1 | diagnostic | isolated IMU bias +0.10 for 6 s (both arms run the relay) | degrade | 2 | 8 |
| K1 | component, P only | supervisor SIGKILL, no restart; cancel at onset + 15 s | stop | 3 (P) | 6 |
| **Total** |  |  |  |  | **130** |

**Expectations** (preregistered as hypotheses; none is a result):
- **LiDAR loss (R1, R3, R4):** both arms stop. B stops through the Collision Monitor within about 1.0 s sim; P is
  expected to stop earlier through the monitor (0.5 s stale threshold) and to resume later (2.0 s recovery and the
  ramp).
- **Odometry source loss (R2):** both arms are expected to stop through Collision Monitor transform failure and Nav2 TF
  failures.
- **Odometry message loss (R5):** B is expected to keep driving, since it uses only stale speed feedback, while P stops.
  This is the clearest exposure difference, but it is exposure, not demonstrated harm.

Enforcement preventing harm is **not** claimed. The matrix has no obstacle-appearance case, so a collision in B is not
expected. P1 (fault-exposed travel) and the recovery and mission-time costs are the informative outcomes.

**Statistics:** §4.5 is unchanged. The unit is the run. With 4–8 runs per arm per scenario, results are descriptive with
bootstrap and exact CIs. The pilot variance decides, before the freeze, whether the core counts are raised. Expected
duration is about 130 × 1.7 min ≈ 3.7 h unattended, with +0.5–1 h contingency.

**Pilot (recommended): 13 runs.** M1, replicate 0: R0, R1, R2, R3, R4 and R5 in both arms, plus K1 (P). It exercises
every injection path, the permanent and intermittent schedules, the onset trigger, the cancel rule, the graph gates and
the masking checks. Estimate 25 min expected, up to 2–3 h if harness defects appear. Pilot data are not pooled.

## 12. Harness (Task 12B, implemented; not yet run in Gazebo)

- **`rar_benchmark`** (`benchmark_harness.py`) offers `plan`, `run`, `analyze` and `verify`. A run goes through these
  steps:
  1. fresh `nav2_benchmark.launch.py` with a unique domain and partition;
  2. stream readiness;
  3. both lifecycle managers active;
  4. (P) a NORMAL decision;
  5. graph gate;
  6. goal;
  7. progress-trigger onset;
  8. gate files switched on the sim clock (K1: SIGKILL of the launch-owned supervisor);
  9. result, cancel or timeout;
  10. gates cleared;
  11. 2 s observation;
  12. `SimSession.stop`;
  13. evidence files.
- **Pure logic** (`benchmark_core.py`):
  - scenarios;
  - seeded block plan with unique run IDs and domains;
  - a run directory that refuses reuse;
  - onset trigger;
  - fault events and the permanent cancel rule;
  - graph checks;
  - fault-exposed travel, stopping time and distance, motion recovery;
  - footprint clearance and contact proxy;
  - masking counts;
  - sim→wall mapping;
  - analysis into `benchmark_scoring`;
  - `MANIFEST.sha256` write and verify.
- **Evidence per run:**
  - `result.json`: spec, identity, versions, events, graph, goal, stops, resources, relay counts;
  - `series.json`:
    - GT;
    - clock;
    - wall- and sim-stamped `/cmd_vel_nav`, `/cmd_vel_smoothed`, `/cmd_vel_limited` and `/cmd_vel`;
    - guarded actuator;
    - decisions, limiter and monitor diagnostics;
    - stream receptions;
    - odom TF receptions;
    - Collision Monitor state;
    - watchdog status;
    - plans;
    - Nav2 log events;
  - `events.jsonl`, `launch.log`, the relay counts, `analysis.json` and `MANIFEST.sha256`.

  `analyze` re-analysis prints only and never writes into a sealed run.
- **Demonstration:** the series hold the trajectory, goals and plans, health, decisions, requested, limited and actual
  velocity, fault edges and Collision Monitor and watchdog activity on a common clock. Onset is a matched route
  position, so runs of one cell can be aligned for side-by-side replay. No dashboard is built yet.

## 13. Limitations added by Task 12B

- The relay is an extra hop and an extra single point of failure in both arms. Relay death equals loss of every stream
  and is not a scenario.
- `drop_topic` and `bias` change `/odom` without changing TF, a partial sensor fault by construction.
- The Collision Monitor's stop on an invalid source is inferred from the installed binary's log string and its
  documented behaviour. It still has to be observed in the pilot.
- No scenario puts an unseen obstacle into the path during blindness, so harm avoidance stays untested.
- The harness has only offline, ROS-only and replay validation; its first Gazebo use is the pilot.

## 14. Task 12C.2 protocol corrections (after the 12C.1 pilot; implemented, offline-tested, not yet run live)

1. **The fault schedule is independent of the navigation result.** In the 12C.1 R1 pilot, Nav2 aborted the goal about
   1.1 s into a LiDAR loss in both arms (AMCL stopped updating, then a controller TF extrapolation error). The harness
   then cleared the gate, so only about 1.2 s of the 3 s fault was applied. Now:
   - an early result is recorded as the mission outcome (time and status when it arrives);
   - the registered schedule and telemetry continue until `schedule_end + 2.0 s`;
   - `schedule_end` is the last window end, or onset + 15 s for a permanent fault;
   - the run stays within the 120 s sim goal timeout and the total wall deadline;
   - an active goal is cancelled only by the permanent-fault rule; the goal is never re-sent;
   - the decision logic is `benchmark_core.next_action`.
2. **Confirmed gate edges.**
   - Fault windows for exposure, leakage, the scorer and stopping/recovery metrics come from the relay's own recorded
     edges: the first message processed under the new mode, on the same host monotonic clock as the recorder. The
     harness gate events are a fallback only.
   - `schedule_deviation` reports start offset and duration deviation per window; `fault_ended_before_schedule` flags
     deviations below −0.2 s or unapplied windows.
   - Without confirmed edges the fault is unconfirmed (`fault_confirmed` false) and leakage is not evaluable (`None`).
   - Leakage counts messages inside confirmed windows, with 0.1 s after the start (messages in flight) and 0.02 s before
     the end (first relayed message after the pass edge; less than one odometry period).
3. **Startup wait.** A demand sample counts as `startup_wait` (reported, excluded from halts and false stops) only
   while no `/cmd_vel` sample has yet been seen in the scored window and, in P, the limiter has not been observed
   outputting zero. There is no time grace: any observed zero command, observed limiter zero, or command that stops
   after it was seen remains a halt or stop.
4. **Mission outcome versus fault telemetry:** success, status and completion time still use goal acceptance → result.
   The scorer and the fault metrics use the observation window (up to gate clearance).

Consequences:
- R1, R3 and R4 now measure the full registered fault, including after an early abort. Because Nav2 itself aborts
  during LiDAR loss in both arms, "recovery during the mission" is not expected for LiDAR faults; motion recovery after
  clearance is then censored (no goal).
- The pilot replay (`results/task12c_2/replay_DIAGNOSTIC_ONLY/`) confirms:
  - the R1 truncation (1.20 / 1.19 s applied);
  - no leakage in any run (the 12C.1 R1 flag was a schedule artifact);
  - R5 applied for 2.99 / 3.02 s;
  - each run's single start-up sample reclassified as `startup_wait`.

  The 12C.1 verdicts and evidence are unchanged.

## 15. Task 12C.4 evidence preservation (after the 12C.3 teardown hang; offline-tested, not yet run live)

- **Evidence first:** `benchmark_harness.finalize` writes `result.json` and `series.json` atomically before any
  cleanup, with relay counts folded in and `cleanup.phase = pre_cleanup`. A hang or kill during cleanup therefore
  cannot lose the recorded mission.
- **Bounded cleanup:** `SimSession.stop` (60 s), recorder destruction (10 s) and ROS shutdown (10 s) each run under
  `benchmark_core.bounded_call`, a monotonic deadline on an abandoned daemon thread. If the stop times out, the launch
  process group is SIGKILLed (the leader is reaped, 5 s wait). The worst case is about 85 s, inside the outer 600 s
  bound. When cleanup did not finish, `main` exits with `os._exit` so that abandoned threads or atexit hooks cannot
  block.
- **Explicit record:** `result.json` holds `cleanup` (per step: ok, timed_out, error, elapsed; `forced_kill`; `ok`),
  plus `infrastructure_problems`. `stops.sim` is `timeout` or `error` when the stop did not complete.
- **Sealing always happens:** result.json is rewritten after cleanup. A failing analysis is recorded as
  `analysis_error`. `MANIFEST.sha256` is written in every case.
- **Evidence status:**
  - `infrastructure_failure`: no accepted goal;
  - `incomplete`: goal accepted, but a failure was recorded or the outcome, GT or clock is missing;
  - `complete` otherwise.

  Cleanup problems are reported separately and do not by themselves invalidate the data. The process exit code is 0
  only for complete evidence with clean cleanup.
- **No overlapping runs:** a run is refused before its directory is created while any benchmark-relevant process is
  alive (`gz sim`, `nav2_benchmark.launch.py`, the relays, the bridge, the reliability nodes).
- **Unchanged:** 12C.1 to 12C.3 evidence and verdicts (12C.3 R1 P stays incomplete).

## 16. Task 12C.6 mission termination correction

In 12C.5, `next_action` ended the run at `schedule_end + 2 s` even while the goal was active, and the run end then
cancelled it (R3, both arms, status 5 at +13 s). Now:
- an active goal is never ended by the fault schedule. For temporary and intermittent faults the run waits for the
  actual goal result, or for the goal timeout (120 s sim, `end_timeout`), whichever comes first;
- if the goal ends early, the run still continues to `schedule_end + 2 s`;
- the permanent-fault cancel rule (onset + 15 s) is unchanged. Its result then ends the run once `schedule_end + 2 s`
  is reached, and if the cancel never completes, the goal timeout bounds the run;
- the total wall deadline, the graph gates and the 12C.4 bounded cleanup and evidence persistence are unchanged;
- goals are never re-sent.

The 12C.5 R3 mission outcomes stay recorded as harness-cancelled; their fault telemetry remains valid.

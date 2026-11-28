# Demonstration Specification: Baseline vs V1 vs V2 (Task 13, Phase I)

Status: **specification only.** No dashboard, video or environment is built in Task 13. Every number shown in a
future demonstration must come from recorded runs: Task 12D (`results/task12d/campaign/`) and Task 13
(`results/task13/benchmark/campaign/`, `results/task13/validation/campaign/`). The run IDs below are those runs. The
demonstration replays recorded evidence; it does not re-simulate for the camera. Every view carries the caption
"Simulation. Exposure, not harm. No obstacle placed in the path during faults."

## 1. Storyline (5 segments, about 4 min)

| # | Segment | Recorded runs (mission M1 unless noted) | Message, from measured evidence |
|---|---|---|---|
| 1 | Clean navigation | `R0_M1_B_r00`, `R0_M1_P_r00`, `R0_M1_V_r00` (Task 13 benchmark) | all three complete the same route; V1/V2 are transparent in clean driving |
| 2 | Odometry topic loss (TF kept) | `R5_M1_B_r00` (12D) vs `R5_M1_P_r00` (12D) vs V2 R5 run (benchmark) | standard Nav2 keeps driving blind (0.45 m); V1/V2 stop in about 0.4 s (0.04 m); V2 returns to NORMAL sooner (adaptive hold) |
| 3 | LiDAR loss 3 s, the mission-continuity case | `R1_M1_P_r03` (12D, aborted) vs `R1_M1_V_r00` (validation) or benchmark V2 R1 | V1 stops safely but loses the mission; V2 stops just as early, waits for evidence, resubmits once and completes |
| 4 | Generic retry vs fault awareness | `R4_M1_G_r00` vs `R4_M1_V_r00` (benchmark), and an R1 G run | the retry control fires goals during the fault and exhausts its budget; V2 sends none and reports `PERMANENT_FAULT` |
| 5 | Component failure | `K1_M2_P_r00` (12D) | supervisor killed: the limiter fails closed within about 0.27 s |

Benchmark run IDs are finalised in `results/task13/benchmark/RESULTS.md` §Demonstration (each the run closest to its
cell median).

## 2. Environment

- **Replay basis (honest):** the recorded TurtleBot3 sandbox world and pillar field. All runs share one world frame
  (map = world), so ground-truth trajectories overlay exactly.
- **Industrial presentation:** an industrial setting (warehouse aisles, racking, marked lanes) may be rendered as a
  visual skin aligned to the same map. It must be labelled **"visualisation; experiments ran in the TurtleBot3
  sandbox"**. Running the benchmark in a new industrial world is a separate experiment and would need its own
  validation (`robot_radius` 0.30 is still unaccepted).

## 3. Synchronized layout (one screen per segment)

```
┌──────────────────────────── top-down map (GT trajectories, aligned at fault onset) ─────────────────────────────┐
│ B (blue) │ V1 (orange) │ V2 (aqua): robot footprint, path so far, fault segment in red, goal marker             │
├──────────────────────────────┬──────────────────────────────┬──────────────────────────────────────────────────┤
│ requested vs actual velocity │ sensor health                │ decisions                                        │
│ Nav2 demand, limiter output, │ LiDAR / odom / IMU state,    │ supervisor state band (NORMAL / STOP_REQUIRED /  │
│ /cmd_vel, GT speed (3 arms)  │ yaw-rate consistency, age,   │ RECOVERY_PENDING), hold in force (V2: 1.0–2.0 s),│
│                              │ valid-message counters       │ mission-manager band (ACTIVE / WAITING /         │
│                              │                              │ SUBMITTING / terminal), goal attempt markers,    │
│                              │                              │ wait reasons (e.g. AMCL_NOT_RESUMED)             │
├──────────────────────────────┴──────────────────────────────┴──────────────────────────────────────────────────┤
│ fault event strip: confirmed relay edges, Collision Monitor stop, Nav2 abort, resubmission, NORMAL               │
├──────────────────────────────────────────────────────────────────────────────────────────────────────────────────┤
│ counters: exposed distance since onset · stop latency · attempts · mission state · elapsed mission time            │
└──────────────────────────────────────────────────────────────────────────────────────────────────────────────────┘
```

**Time alignment:** sim time from fault onset (the matched route position). Wall-time latencies are labelled
"guest wall, about 9 % slow".

## 4. Data sources (all already recorded per run)

| View | Source |
|---|---|
| Trajectory | `series.json` `gt` |
| Velocities | `twist.smoothed`, `twist.limited`, `twist.cmd_vel` |
| Sensor health | `monitor` (state changes) |
| Decisions | `decision` (state, reasons; V2 runs also `recovery_hold_s`, `recovery_basis`) |
| Limiter | `limiter` |
| Mission | `mission` (state, attempts, wait reasons, attempt log) and `mission_events.jsonl` |
| Goals | `goals` (Nav2 goal-status stream) |
| Fault edges | `result.json` `relay_counts.…edges` |
| Collision Monitor | `cm_state` |

## 5. Outcome panels (end card)

Taken from `results/task12e/figures/` and `results/task13/benchmark/figures/`:
- mission outcome bars per scenario (V1 0/14 vs V2 in R1/R2);
- exposure strip plot (B vs V1 vs V2);
- attempts and submissions during faults (G vs V2);
- recovery latency (fixed vs adaptive);
- completion-time cost;
- false-stop bound.

Every panel keeps n, CIs and "historical" labels.

## 6. Must not appear

- Real-world safety claims.
- "Collision prevented".
- Pooled historical and new runs without labels.
- Re-simulated "best take" runs.
- Unlabelled industrial skin.

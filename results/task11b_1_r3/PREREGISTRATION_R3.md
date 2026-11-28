# Task 11B.1 r3 preregistration: targeted A1 and A5 closure (session a08)

Status: frozen before motion. One Gazebo session (`a08`) is authorized by the owner, conditional on preflight.

## Authority and preserved results
- `results/task11b_1/PREREGISTRATION.md` (SHA-256 `cf80ef3b…236`) stays authoritative for A1 and A5 (thresholds,
  time bases, clearance limits, guards). The r2 preregistration (`results/task11b_1_r2/PREREGISTRATION_R2.md`,
  verified by the r2 `freeze.sha256`) and its results stay as recorded.
- a06's registered verdicts are unchanged and stay part of the record: A1 NOT EVALUABLE, A5 FAIL, with G0, A2, A3 and A4
  PASS. So are b07 (G0 PASS, B3 PASS), b03 (B1) and b05 (B2). The r3 replay of a06
  (`a06_replay_r3_DIAGNOSTIC_ONLY.json`) is diagnostic and replaces no verdict.
- The robot source is unchanged: `src_fingerprint` `11a2ed41…8344` (83 files) and watchdog `29b3378b…51f6`, checked
  against `results/task11b_1_r2/FROZEN_SOURCE.json` before launch. a06 (A2–A4) and b07 (B3) therefore ran on the same
  final source as a08.

## Changes (results/task11b_1_r3/tools; diffs `harness_r3.diff`, `scorer_r3.diff`)
| Change | Defect | Why it does not ease a criterion |
| --- | --- | --- |
| Harness: `a1_window_ready` (> 2.0 sim s after drive start = the rotation phase's existing rule) also gates the full-mode forward odometry fault | a06 injected 0.67 s after drive start, before the scorer's 1.0 s settle, so the forward window was empty | Settle 1.0 s, speed thresholds, motion requirements and window scoring unchanged; it only delays a fault |
| Harness `--a-mode normal_cm`: same launch, relays, G0/identity/pre-motion gates, nav-idle check, rest proofs. NORMAL rotation (0.5 rad/s) and NORMAL forward (0.10 m/s) segments end when the window rule holds (forward also at the existing 0.45 m approach guard), then the unchanged Collision Monitor approach. No fault injection | A full Session A repeat would redo the passed IMU/odometry faults. With the 2.0 s rule, the full forward phase reaches the 0.45 m guard during recovery, which would truncate A4 | Same segments and commands as Session A; A2–A4 are not re-scored from a08 |
| Scorer r3: A5 pairing is causal. An output is reduced only below every limiter sample received in the preceding 0.20 s (existing `C['pair_max_age_wall']`) or within `P['align_tol']` 0.01 s after it. A later sample can only excuse a reduction. Outputs with no causal sample are unpaired | The frozen scorer compared outputs with limiter samples up to 0.01 s in the future (a06: CM 0.050 vs later limited 0.075 during the ramp) | `P` and `C` unchanged (tested); a reduction before the reported action still fails (tested) |
| Scorer r3: A1 tracks `rotation_normal`/`forward_normal` when present | new segment labels | same `_track` rule and tolerances |

Deterministic checks (`tools/test_r3_offline.py`, 9 passed):
- unchanged output during a ramp is not a reduction (the frozen scorer counted one);
- a genuine reduction after the reported action passes;
- a reduction before the reported action fails;
- missing limiter samples leave outputs unpaired;
- reordered receipt can only excuse a reduction;
- `P` and `C` are unchanged;
- the a06 registered verdicts are preserved;
- the window rule guarantees a scoreable window, and a06's timing is rejected.

## a08 procedure, gates and acceptance
- `run.sh a08` with token `authorized-a08`: Session A, domain 225, start `(-2.0, 0.0, 0.0)`, monitor and supervisor
  on the relayed `/rar_fault/{imu,odom}` (pass-through, no gate file), `--a-mode normal_cm`, wall limit 360 s.
- Prerequisites:
  - r3 and r2 freezes verify; both earlier preregistration hashes match;
  - `identity` equals `results/task11b_1_r2/FROZEN_SOURCE.json`;
  - no leftover Gazebo or launch processes; fresh run directory.
- Gates as Session A: relay graph checks, sensors ready, Nav2 active, supervisor NORMAL, G0 and identity hard gates,
  pre-motion gate, nav idle, verified rest before rotation, after rotation, after alignment and after forward, NORMAL
  before the approach, 0.45 m forward guard, 0.03 m hard CM guard, alignment success.
- Acceptance, scored by `tools/enforcement_analysis_r3.py` (thresholds from the original preregistration):
  - **A1 NORMAL**: steady GT within 0.02 m/s of 0.10 m/s (forward) and within 0.05 rad/s of 0.50 rad/s (rotation); caps
    0.15 m/s and 0.50 rad/s;
  - **A5 Collision Monitor**: limiter permits; measured reduction or zero with demand present; first reduction no
    earlier than the reported CM action minus 0.20 s sim (`cm_join_sim`); clearance at least 0.05 m; no contact; guard
    not tripped.
- Recorded and not scored: limiter `revoke_problem` and `realtime_steps`, clean false transitions, RTF, resources.
- Abort: any failed gate, a total wall time over 360 s, or the guards. No retry and no further session.

## Known limitations
- Single session; guest monotonic wall clock is about 9 % slow against NTP (not calibrated).
- B1/B2 predate the limiter clock fix.
- Multi-case goal sequencing is not validated live.
- The supervisor's reception conversion keeps a conditional fail-open path under backward realtime steps (bounded at
  about 2.5 s extra NORMAL after a supervisor stall with monitor loss; never observed here). Not covered by any 11B.1
  criterion; to be fixed before enforcement becomes a default or benchmarks start.

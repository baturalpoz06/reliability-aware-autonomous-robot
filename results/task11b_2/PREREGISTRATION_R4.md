# Task 11B.2 preregistration: combined B1/B2 on the hardened source (session b09)

Status: frozen before motion. The owner authorized up to two focused sessions; this protocol uses one (`b09`). The
second stays unused unless the owner decides otherwise after b09.

## Authority and preserved results
- `results/task11b_1/PREREGISTRATION.md` (SHA-256 `cf80ef3b…236`): B1, B2, common motion, graph, freshness, stopping
  and recovery rules, all unchanged. The targeted continuation preregistration (`1f893f34…bc3`) is the authority for
  the restart gate. Both hashes are checked by `run.sh`.
- Every earlier verdict stands as recorded (b03 B1, b05 B2, a06, b07, a08). None of those runs exercised the
  Task 11B.2 source.

## Source change since a08 (production)
- `safety_supervisor_node.py`: reception time via `velocity_limiter.ReceptionClock` and `clock_pair` (unchanged
  limiter code). A report with an inconsistent reception time is not accepted (`reception_unknown`). The status adds
  `reception_unknown`, `realtime_steps` and `last_realtime_step_s`. Engine `safety_supervisor.py`, timeouts, recovery
  gates, envelopes and immediate STOP are unchanged.
- Tests: 6 new node tests in `test_safety_supervisor_node.py`. On the old node the backward-step stall publishes NORMAL
  on 1.2 s-old evidence; on the new node it publishes STOP (DIAGNOSTICS_STALE).
- The limiter shutdown hang is not reproduced (0/30 ROS-only; 1/9 recorded teardowns) and not changed.
- Identity: `FROZEN_SOURCE.json` (written from `run.sh identity` before launch).

## Impact on earlier acceptance results
| Result | Still applicable? |
| --- | --- |
| A1–A5 (a06, a08), B3 (b07) | Ran on the pre-11B.2 supervisor. Without realtime steps the new conversion gives the same reception times (unit tested; the changed code is the shared `ReceptionClock`), so the conclusions carry over. They are not re-run and are labelled as run on the previous source |
| B1 (b03), B2 (b05) | Ran on the pre-11B.1 limiter and pre-11B.2 supervisor, the paths these changes touch (decision freshness, diagnostic freshness): re-verified live in b09 |

## b09 procedure (harness `tools/enforcement_validation_r4.py` = r3 plus recording of `reception_unknown`)
`run.sh b09` with token `authorized-b09`: Session B, domain 226, shipped enabled launch, live sensor paths, start
`(-2.0, -0.5, 0.0)`, `--kill-sequence monitor supervisor` (no `--restart`, so the supervisor stays dead), wall limit
360 s. Gates are unchanged from r2/r3.
- **Leg selection:** fresh rest pose and a leg of at least 0.60 m among the preregistered poses. The first leg is the
  1.0 m outbound leg; the second is expected to be a re-sent outbound leg of about 0.75 m (corrected sequencing).
- **Motion checks:**
  - movement at least 0.20 m and at least 0.05 m/s, with progress toward the goal;
  - pre-fault: at least 0.25 sim s of fresh GT and a nonzero guarded command;
  - fault gate: fresh NORMAL decision and limiter, one decision publisher, enforcement active, exclusive graph.
- **Target identity:** one target GID, owned process identity, pidfd SIGKILL.
- **Between cases:** confirmed goal cancel or result, rest proof, and the frozen restart gate (single replacement GID,
  dwell of at least 2 wall s and 1 sim s, recent NORMAL, guarded zero, 40 wall s limit).

## Acceptance (scored by `results/task11b_1_r3/tools/enforcement_analysis_r3.py`; B gates are those of the frozen scorer)
- **B1:** supervisor STOP with a stale or missing-diagnostics reason within 0.8 wall s of the kill; limiter zero within
  0.10 wall s of STOP; GT rest within 1.5 wall s of the kill; no post-stop guarded nonzero before qualifying recovery;
  moving at the kill.
- **B2:** limiter zero within 0.6 wall s of the kill; guarded zero and GT rest within 1.0 sim s of the limiter zero;
  moving at the kill.
- **Restart and recovery:** the restart gate passes and the second leg reaches verified motion (required for B2 to run).
- **Observed and reported (no threshold):**
  - limiter and supervisor teardown (exit or escalation);
  - clean false transitions and unexpected zeros with demand;
  - `revoke_problem`, `reception_unknown`, `realtime_steps`;
  - RTF and resources.
- **Abort:** any failed gate stops the sequence (evidence kept, no signal); no retry; no further session without owner
  decision.

## Limitations
- One session; guest monotonic wall clock about 9 % slow against NTP (not calibrated).
- Teardown hang: root cause not established.
- Statistical false-stop rates are not addressed.

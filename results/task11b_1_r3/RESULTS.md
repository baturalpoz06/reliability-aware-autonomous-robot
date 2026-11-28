# Task 11B.1 r3: targeted A1/A5 session a08 and final acceptance (26 November 2026)

## a08 (Session A, `--a-mode normal_cm`, domain 225; wall 10:31:48–10:32:48 local)
- **Identity:** equals `results/task11b_1_r2/FROZEN_SOURCE.json` (src `11a2ed41…8344`, 83 files; watchdog `29b3378b…`).
  r3 freeze `freeze.sha256` = `bf444d48…6966`; r2 freeze verified at launch.
- **Run:** no harness failures. The forward segment ended on the window rule (2.0 s) at clearance 0.491 m (guard 0.45 m).
  Scored by `tools/enforcement_analysis_r3.py` → `live/a08.analysis.json`.
- **Teardown:** `rar_velocity_limiter` did not exit within 5 s of SIGINT. SIGTERM is ignored by design in its `finally`,
  so it was SIGKILLed (`escalated`). This happened after motion and scoring. 1 of 2 normal teardowns on this source
  (a06 clean); cause not investigated. No orphaned processes afterwards.

| Check | Verdict | Measurements |
| --- | --- | --- |
| G0 | PASS | |
| A1 NORMAL | PASS | rotation: GT 0.500 rad/s, error 0.000 (tol 0.05), 21 points; forward: GT 0.100001 m/s, error 0.000001 (tol 0.02), 21 points, window sim 20.932–21.933; caps: 512 samples, max 0.10 m/s, 0.50 rad/s |
| A5 Collision Monitor | PASS | limiter permits (max 0.10); 106 paired, 0 unpaired, 80 reduced, 9 zero with demand; first reduction sim 26.289, the same instant as the reported FootprintApproach; clearance 0.240 m (limit 0.05), no contact, guard not tripped |
| A2–A4 | not run in a08 (by design) | already PASS in a06 on the same source |

Clean observations: 25.7 s wall, 0 false transitions, 0 non-NORMAL decisions, 0 unexpected limiter zeros, 10 CM zeros
(approach); RTF 0.92–1.02. One realtime step (+2.923 s) was counted by the limiter (`realtime_steps` 1), with
`revoke_problem` empty throughout.

## Final Task 11B.1 acceptance

| Criterion | Verdict | Evidence | Source |
| --- | --- | --- | --- |
| G0 | PASS | a06, b07, a08 (also b03, b05) | final |
| A1 | PASS | a08, r3 scorer (a06: NOT EVALUABLE, preserved) | final |
| A2 | PASS | a06 | final |
| A3 | PASS | a06 | final |
| A4 | PASS | a06 | final |
| A5 | PASS | a08, r3 scorer (a06: FAIL, preserved) | final |
| B1 | PASS | b03 | historical, before the limiter clock fix |
| B2 | PASS | b05 | historical, before the limiter clock fix |
| B3 + watchdog | PASS | b07 | final |

**Qualifications.**
1. B1/B2 ran before the limiter clock correction, on code that the correction changed. The original preregistration
   asks for final reviewed source. Without realtime steps the new conversion equals the old one (tested); a06, b07 and
   a08 exercised the corrected limiter live.
2. A1 and A5 pass under the r3 harness timing rule and the r3 causal pairing, both introduced after a06 and frozen
   before a08. The thresholds are unchanged.
3. Multi-case goal sequencing is validated offline only.
4. Guest monotonic wall clock: about 9 % slow against NTP, not calibrated.
5. Single sessions in simulation; no statistical or physical-safety claim.
6. Supervisor reception conversion: a conditional fail-open under backward realtime steps. It can add up to about 2.5 s
   of NORMAL after a supervisor stall combined with monitor loss; never observed here, outside the 11B.1 criteria.
   Fix before any enforcement default or benchmark.
7. One limiter teardown escalation (above).

# Erratum (added in Task 14; Task 13 files are not modified)

## 1. Cause of the R3_M2_F_r00 abort

`RESULTS.md` (negative finding 2) and `docs/V2_FAULT_TOLERANT_NAVIGATION.md` §9 described this abort as
"progress-checker-driven". Task 14 re-read the run's recorded `rosout` (`campaign/runs/R3_M2_F_r00/series.json`, read
only). The actual sequence was:

| Sim time from onset | Source | Message |
|---|---|---|
| +9.67 s | controller_server | `Failed to make progress` (after repeated safety stops) |
| +9.69 s | controller_server | follow_path aborted, then a new FollowPath goal at +9.70 s |
| +9.95 to +18.03 s | controller_server | `Passing new path to controller` (navigation continuing) |
| +18.89 s | bt_navigator | `Timed out while waiting for action server to acknowledge goal request for compute_path_to_pose` |
| +18.90 s | bt_navigator | `Goal failed`; navigate_to_pose aborted |

The behaviour tree recovered from the progress failure. The goal was lost to a **planner action-acknowledgement
timeout** about 9 s later, while the controller loop rate had dropped to 4.5–17.5 Hz (host load). That failure is not
directly caused by the safety stop. The mission manager's classification ("unrelated", mission failed) was therefore
**defensible**, not the attribution defect it was reported as. The Nav2 `error_code` of this abort was not recorded
in Task 13.

## 2. Freeze discrepancy

`docs/V2_FAULT_TOLERANT_NAVIGATION.md` was listed in `FROZEN_SOURCE.json` and was extended during the campaign
(documentation sections 6–9). A Task 14 hash check confirmed it as the only changed frozen file. Every
execution-relevant frozen file (source, launch, params, BT, harness, scorer, campaign runner, plan, preregistration,
extraction script) was unchanged throughout. Every run's recorded source fingerprint is `2987dd5d…`.

The Task 13 numerical results, verdicts and figures stand as recorded.

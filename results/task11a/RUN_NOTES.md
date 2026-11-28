# Task 11A run notes (append-only)

- Task start 07:09:05Z. Pre-registration hash `dcdb7038…` logged 07:15:38Z, before the replay and the demonstration.
- Replay R: the first attempt crashed in the analysis (StopIteration: never NORMAL) because the node's provenance check
  compared the monitor's `topic` key (`scan`, the parameter value) with `/scan`. Fixed in `safety_supervisor_node.py`
  (`topic_name`), test added, replay re-run unchanged → R1–R5 met. No threshold changed.
- Demonstration `t11a_d01` (domain 226) 07:17:43–07:19:27Z, run once, fingerprint `d768246164ea`: D1–D4 met. Shutdown:
  gz stopped through `/server_control` (2.02 s, exited), then `ros2 launch` escalated the `gz` process to SIGTERM and
  SIGKILL; harness result `sigterm`; no leftover server or world file. Recorded only (Task 9 C7 family).
- After the demonstration: lint-only edits (line wraps, one unused import). Final source in `final_source/`.
- The demonstration had 0 NO_CLOCK records (monitors started after the clock ran), so the Task 10C NO_CLOCK fix was not
  exercised in Gazebo.
- `results/task10c/run/t10c_p01.json` was read only (hash checked before and after the replay).

## Post-review changes (verification review; earlier entries kept as written)

- M1: freshness now uses the DDS reception time converted to `time.monotonic` (`reception_monotonic`); backlog tests added.
- M2: after a STOP episode recovery needs clean clock/LiDAR/odometry and ends in NORMAL (everything clean for 2 s) or
  DEGRADED (a DEGRADED-level condition present); previously only NORMAL, so a dead IMU held a zero envelope forever.
- M4: UNKNOWN duty-cycle rule (≥ 30 % of the evaluations in 1 s, ≥ 5 samples) in addition to the 0.25 s grace.
- Replay re-run as a regression check (not pre-registered for the revised code): the first post-review version failed
  R1/R4 (`analysis/replay_t10c_p01_post_review.json`); fixed; `replay_t10c_p01_post_review_fix.json` meets R1–R5 with the
  original numbers. The replay tool now refuses to overwrite an output file.
- The Gazebo demonstration was **not** repeated with the revised engine.
- Final source `f8bebe4855cd` (after two comment wraps): replay `replay_t10c_p01_final.json` R1–R5 met; 129 focused tests;
  unit suite 322/0/27; flake8 clean. Pre-review records (`f0c84d3a02f7`) kept in `final_source/pre_review/`.

# Task 11B run notes (append-only)

- Task start 07:45:15Z. Baseline: Task 11A source unchanged (`f8bebe4855cd`), replay re-run into `baseline/` (R1–R5 met),
  47 supervisor tests. Installed Collision Monitor 1.3.13: event-driven (no timer).
- Pre-registration hash `24fcc23c…` logged 07:51:54Z, before any Task 11B simulation run. `analyze.py` was written while
  session A ran, before its data was opened (session record only).
- Session A `t11b_a01` (domain 225) 07:53:48–07:55:03Z, fingerprint `30e0da9803ad`: A1, A3, A4, A5 met, A2 not met as
  worded (window included post-NORMAL re-acceleration; post-hoc: max 0.25 rad/s before NORMAL), A7 0 false decisions.
  Clean shutdown.
- Session B `t11b_b01` (domain 224) 07:55:48–07:57:17Z, same fingerprint: B1, B4, B5 met; B2 first analysed as failed
  (analysis bug: unbounded search after the limiter restart; `analysis/t11b_b01_analysis_v1.json` kept), met after the
  correction; B3 met as worded but its motion part vacuous (robot already at rest: the restarted limiter had no decision
  yet, about 2.5 s of DDS discovery). Clean shutdown; killed groups reported alive at the end = zombie leaders, no process
  left.
- Harness defect: restarted processes reused the log-file names, overwriting the killed processes' logs.
- After the sessions: lint-only edits (limiter node line wraps, a test docstring). Final source in `final_source/`.
- Final source `7615c597caca`: 163 focused tests, unit suite 356/0/27, flake8 clean.

## Post-review changes (verification review; earlier entries kept as written)

- M2: the limiter keeps its decision ordering memory across malformed messages, requires exactly one publisher on the
  decision topic (zero otherwise; found while testing: the first version only rejected > 1, a test with 0 publishers
  failed), checks the resolved output name, rejects an infinite timeout. Tests added (40 limiter tests, 3 runs).
  Not re-run in Gazebo.
- M3: post-hoc A2/IMU figures written to `analysis/t11b_a01_posthoc.json` (tool `posthoc_a01.py`). The as-run source of
  the sessions (`30e0da9803ad`) was not kept, so "lint-only" cannot be shown by diff.
- M1: the shipped `nav2_enforced.launch.py` with `start_reliability_nodes:=true` was never run; listed as a condition.
- Final source `7ea5d67ba223` (post-review): 169 focused tests, unit suite 362/0/27, limiter tests 3x green, flake8 clean.
- Evidence check: no file under results/task9 … task11a was modified. One file was ADDED: my Phase 1 baseline step loaded
  `results/task11a/tools/replay_t10c.py` through importlib, which wrote `results/task11a/tools/__pycache__/
  replay_t10c.cpython-312.pyc` (10:45:37 local). Left in place (regenerable cache), disclosed. The Task 11A source hash
  manifest no longer matches `setup.py` because Task 11B added the `rar_velocity_limiter` entry point.

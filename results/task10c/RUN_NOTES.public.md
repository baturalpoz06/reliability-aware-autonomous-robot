> **Publication-safe copy of results/task10c/RUN_NOTES.md (prepared for publication, 2026-11-28). Names of local development tools and review roles were replaced by neutral descriptions, local paths were shortened and lines about local development-tool files were omitted; scientific content, data and decisions are unchanged. Original SHA-256 3c8997777a409d340676e5c0c79ff1f9a4cfc85a9a00677035f9c43e1e15be90, kept in the local evidence archive.**

# Task 10C run notes (append-only)

- Task start 11:58Z. Interrupted by a usage limit after the stall-counter fix; resumed 12:20Z (state verified from files).
[line concerning a local development-tool file omitted in this publication copy]
  `WSLInterop` binfmt handler is missing, so `powershell.exe` cannot execute; hook files and registrations are intact
  (dry-run tests 26/0 and 15/0). Not repaired (needs sudo or a WSL restart).
- Pre-registration hash `59ecd830…` logged 12:08:58Z; session `t10c_p01` (domain 227) 12:09:46–12:10:27Z, run once; clean
  shutdown (gz 0.67 s, no escalation, no leftover). Fingerprint during the session `1472e385f058`.
- `analyze.py` was written while the session ran, before its data was opened (this rests on the session record).
- Results: E1–E4 met; **E5 not met as worded** (2 STALLED records after resume request + 0.3 s, while the clock was still
  frozen: the first clock change came 0.395 s after the request); replay B **not met** (2 extra episodes in t10b1_r02
  start-up, inside recorder receipt gaps; cause ambiguous).
- Defect found in the session: the NO_CLOCK start-up period counted as a stall episode (`stall_count` 2). Fixed after the
  session (`sensor_health.py`, plus a test assertion). Then three lines wrapped for the 120-column style. Final source
  `ea16e0cc63a0`; records of the pre-wrap source `1b3eb7123a9c` kept in `final_source/pre_lint/` (275/0/27 there too).
- `results/task10b/final_source/file_sha256.txt` no longer matches five files because Task 10C changed them; the Task 10B
  evidence files themselves were not modified (no file under results/task9, task10, task10b, task10b_1 changed during 10C).
- Watchdog plugin hash unchanged (`29b3378b…`, the same as in the Task 10B.1 runs).

## Post-review corrections (verification review; earlier entries kept as written)

- **M2 defect fixed:** before the first `/clock`, `MonitorSet.evaluate` also returned `stalled = true`, so the NO_CLOCK period
  of `t10c_p01` published `clock_stalled=true` on the sensors and `CLOCK_STALLED` on consistency (the `sim_clock` state was
  NO_CLOCK). "The reported states were correct" in the first doc draft was wrong. Now only a clock that has run can stall;
  unit test asserts it; not re-run in Gazebo.
- **M3:** a monitor started while paused is RUNNING (and messages queued at the frozen value can look HEALTHY) for the
  first ≤ 0.5 s; the doc claim "never RUNNING or HEALTHY" was wrong. The restart test now feeds frozen-value messages and
  asserts the documented window.
- **M1:** the gap statistics behind the 0.5 s bound are now produced by `tools/clock_gaps.py` (`analysis/clock_gaps.json`).
  They correct the first draft: outside recorder blocks p99.9 is 0.11–0.12 s (not ≤ 0.09 s); 0.26 s is the maximum only
  during the monitoring phase; start-up gaps of 0.42–1.11 s occurred, each inside an all-topic receipt gap.
- Final source `576b141b1cb1` (`final_source/`): 82 sensor tests, unit suite 275/0/27, src flake8 clean. Records of
  `ea16e0cc63a0` moved to `final_source/pre_review/`.

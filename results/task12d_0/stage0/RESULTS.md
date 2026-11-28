# Task 12D.0 Stage 0 (M2 validation; not part of the primary dataset). Harness: frozen 12C.6 (`FROZEN_SOURCE_USED.json`)

| Run | Outcome | Mission s | Graph | Evidence / cleanup | Min clr m | False stops |
| --- | --- | --- | --- | --- | --- | --- |
| R0_M2_B | SUCCEEDED | 38.0 | pass | complete, MANIFEST OK, SIGINT | 0.177 | 0 (1 startup_wait) |
| R0_M2_P | SUCCEEDED | 36.9 | pass | complete, MANIFEST OK, SIGINT | 0.172 | 0 (1 startup_wait) |
| R5_M2_B | **not run**: the harness refused (rc 1 after 1.2 s, no run directory) | – | – | – | – | – |
| R5_M2_P | not attempted (batch stops on failure) | – | – | – | – | – |

**Defect:** the 12C.4 conflict guard matched substrings of any command line. A concurrent operator shell command
(a `bash -c` running tests whose text contained `gz sim` and `stream_relay`) was taken as a benchmark process. This is
not a safety issue, and no evidence was produced. It was fixed after Stage 0: `benchmark_core._is_benchmark_process`
matches argv executables and modules, and shells and tools are never matched. Covered by a regression test. Per the
stop rule, R5 M2 was not retried. **M2 mission feasibility is shown for R0 only; R5 on M2 is unvalidated.**

## Task 12D.1 completion (frozen 12D.0 source, corrected ownership check)
| Run | Outcome | Mission s | `/odom` dropped | TF in window (max gap) | Exposure 3 s m | Response | Min clr m | Evidence |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| R5_M2_B | SUCCEEDED | 38.2 | 84 (3.02 s), 0 leaked | 84 (0.042 s) | 0.451 | no stop | 0.159 | complete, MANIFEST OK, SIGINT |
| R5_M2_P | SUCCEEDED | 47.5 | 83 (2.99 s), 0 leaked | 82 (0.042 s) | 0.040 | STOP_REQUIRED 0.18 s; rest 0.36 s / 0.040 m; motion 3.1 s after clear | 0.177 | complete, MANIFEST OK, SIGINT |
Stage 0 passed; no conflicting processes after the runs.

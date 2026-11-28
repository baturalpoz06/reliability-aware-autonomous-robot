# Task 12C.1: limited comparative pilot (6 authorized runs, M1, rep 0). Single replicates: descriptive only.

Source: `FROZEN_SOURCE.json` (git `0dcb6f0` dirty, src fingerprint `1ce9c7355f7d0b29…`, 92 files; watchdog `29b3378b…`;
installed launch/params = src). Runs: `runs/<run_id>/` (each with `MANIFEST.sha256`; all 6 verify OK). Operator log:
`operator.log`. Every run passed the graph gate: the relay was the sole `/scan` and `/odom` publisher, the bridge was
the sole `/rar_raw/*` publisher and absent from `/tf`, Collision Monitor was the sole `/cmd_vel` publisher, and the arm
wiring was as specified. The relay reported no foreign publishers. Collision Monitor and watchdog were enabled.

| Run | Goal | Mission s (sim) | Fault applied | Exposed travel 3 s | Stop (onset → rest) | Detection (P) | CM | Recovery | Min clear. m | False stops | Shutdown |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| R0 B | SUCCEEDED | 47.8 | – | – | – | – | 0 | – | 0.181 | 0 | sigterm |
| R0 P | SUCCEEDED | 39.8 | – | – | – | – | 0 | – | 0.186 | 0 | sigint |
| R1 B | ABORTED at +1.19 s | – | LiDAR drop, **truncated at 1.2 s** (6 scans) | 0.157 m | 1.13 s, 0.157 m (CM "invalid source" +0.96 s) | – | 1 | n/a | 0.235 | 0 | sigint |
| R1 P | ABORTED at +1.12 s | – | LiDAR drop, **truncated at 1.2 s** (6 scans) | 0.079 m | 0.61 s, 0.079 m | STOP_REQUIRED 0.39 s wall | 1 (+0.87 s) | n/a | 0.235 | 0 | sigint |
| R5 B | SUCCEEDED | 30.2 | `/odom` drop 3.0 s (83 msgs), TF kept | **0.447 m** | **no stop** | – | 0 | – | 0.179 | 0 | escalated (4) |
| R5 P | SUCCEEDED | 44.3 | `/odom` drop 3.0 s (84 msgs), TF kept | **0.047 m** | 0.40 s, 0.047 m | STOP_REQUIRED 0.20 s wall; NORMAL +5.7 s | 0 | motion 3.59 s after clear | 0.179 | 0 | sigint |

## Observations
- **R1:** the baseline stops during LiDAR loss. The Collision Monitor stop on an invalid source was observed at
  +0.96 s sim. In both arms Nav2 then aborted the goal: AMCL stopped updating, the controller's TF lookup failed with
  "extrapolation into the future", and the controller aborted. P stopped earlier (0.61 vs 1.13 s) and shorter (0.079 vs
  0.157 m).
- **R5:** B kept driving through the 3 s `/odom` loss (0.447 m) and succeeded. P stopped in 0.40 s (0.047 m), recovered
  and succeeded. P's mission time was longer (44.3 vs 30.2 s), but the two R0 runs already differ by 8 s, so no
  overhead estimate is possible from n = 1. No harm was demonstrated in B: its localization comes from TF, which was
  intact.
- **Exposure equivalence:** R5 was equivalent (83 vs 84 messages dropped, TF delivered 80 vs 81 times). R1 had identical
  gate edges in both arms, but both arms were truncated.
- **Resources:** peak session RSS 1.39–1.77 GB (P about 0.1–0.25 GB higher). Minimum MemAvailable 1.70 GB. RTF 0.998–1.001.

## Harness and analysis defects (evidence preserved; nothing retried)
1. **The fault ends at goal end.** The harness clears the gates when the goal result arrives. Nav2 aborts about 1.1 s
   into a LiDAR loss, so R1/R3/R4 as specified (3 s loss with recovery during the mission, intermittent, permanent)
   cannot run. A preregistered change is needed: either keep the schedule running for its full duration after an early
   result (observe-only), or treat the Nav2 abort itself as the R1 outcome.
2. **Masking check uses the scheduled window, not the actual gate edges.** R1 `masking_ok=False` is an artifact: the
   scans came after the gate was cleared at +1.21 s.
3. **One-sample start-up halt.** Each run has one `unattributed_halt` 0.04–0.08 s after goal acceptance, before the
   first `/cmd_vel`. It is a scorer artifact present in both arms. The scorer needs a start-up grace.
4. **Watchdog timeout in R5 P.** One timeout during P's stop: the command stream paused while stopped. Expected, not a
   defect.
5. **Shutdown:** R0 B needed SIGTERM and R5 B had launch escalations (known teardown issue, bounded).

No safety issue found. No statistical or real-world claims.

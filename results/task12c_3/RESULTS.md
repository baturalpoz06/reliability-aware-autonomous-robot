# Task 12C.3: minimal LiDAR revalidation (2 authorized runs, R1/M1). Frozen 12C.2 harness verified (freeze.sha256 OK, 0 file mismatches, installed harness 0968fd601bce)

| Run | Outcome | Fault (confirmed relay edges) | Leakage / duplicates | Stop | CM | False stops | Startup | Evidence |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| R1 B | Nav2 ABORTED +1.17 s (status 6, recorded at arrival) | 3.00 s (dev +0.001 s), 15 scans dropped, schedule continued after abort | none / none (graph gate pass) | onset → rest 0.97 s, 0.131 m; motion recovery censored (no goal) | 1 (invalid source) | 0 (1 intended, 1 cm_stop) | 1 startup_wait | complete, MANIFEST OK, clean SIGINT shutdown |
| R1 P | Nav2 ABORTED +1.19 s | 3.00 s (relay edges), 15 scans dropped, schedule continued after abort | no foreign publishers; graph gate passed | not evaluable (series lost) | – | – | – | **incomplete**: events.jsonl, launch.log and relay counts only |

**Material harness defect (R1 P):** the run hung after `gates_cleared`, during teardown. `ros2 launch` had already
escalated children (26 escalation lines). The 420 s harness deadline is enforced only in the mission loop, so the
outer `timeout 600` killed the harness before it wrote `result.json`, `series.json`, `analysis.json` or the manifest.
No processes were left behind. The exact blocking call (SimSession.stop/gz teardown or recorder destruction) is not
established; no debugging was done.

Fix proposed before further live runs:
- write `result.json` and `series.json` before `SimSession.stop`;
- bound the teardown with a wall-clock limit;
- then seal the manifest.

The 12C.2 schedule decoupling is confirmed live in both runs.

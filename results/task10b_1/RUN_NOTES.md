# Task 10B.1 run notes (append-only)

- Task start about 13:30 local (+0300) = 10:30Z. Pre-registration hash `dff7cb15…` logged 10:48:27Z; amendment hash
  `6e3d0039…` logged 10:52:40Z (see `prereg_hash_log.txt`).
- **Development probes (no fault, no motion) before the pre-registration:** two launches on domain 224 to test window capture
  and framing; they produced no evidence and were not recorded as runs. Disclosed in the pre-registration.
- **t10b1_r01** (domain 225, 10:48:33–10:50:47Z): completed; shutdown clean (Gazebo stopped through `/server_control`
  1.06 s, both launches `sigint`, no escalations, no leftover gz server or world file). The RViz process was still alive at
  the harness's leftover check (recorded in the JSON as `gui_leftovers`); it had exited when checked again about a minute later
  (no process found). The harness now waits for GUI exit before recording.
- r01 outcomes: criteria M, D, R, F, G met for both onsets; Nav2 goal ABORTED (N not met); video criteria met.
- **Pre-registration rule honoured:** the IMU-fault window was not changed, no threshold or parameter was changed, and r01 was
  not re-run. The analysis script was written while r01 ran, before the data was opened.
- **t10b1_r02** (domain 226, 10:52:48–10:54:43Z): Nav2-only retry (Amendment 1), clean shutdown (1.59 s, no escalations);
  goal SUCCEEDED. The harness changed between r01 and r02 only in: `--nav-only`, brighter status-bar colours and a second
  status line, a wait for GUI exit; the r01 version is kept (`tools/session_run_r01.py`, hashes in
  `run/tools_sha256_at_r01.txt`). `analyze.py` gained the `--nav-only` report after r01 and before r02's analysis.
- **Observation, not a result of the experiment:** one-record per-sensor UNKNOWN/STALE flickers of the IMU (r01 at stamp
  44.319, which made consistency UNAVAILABLE for 0.5 s) and of IMU and odometry in r02 during warm-up (26.151). The recorder
  saw no data gap. Cause not verified (hypothesis: monitor process scheduling under load).
- Frozen evidence check: no file under `results/task9`, `results/task10`, `results/task10b` was modified after 12:25 local
  (the end of Task 10B); the 12 Task 10B final-source hashes still match; `src/` unchanged by this task (fingerprint
  `bc129622f83d` recorded in both run JSONs).
- Video files total 9.2 MB; nothing was staged.
- r02 gate detail: 12 of 13 Task 7 gate checks pass; T13 (real-time factor during the goal ≥ 0.8) failed at 0.751 because of the
  GUI and capture load. r01's goal failed T1, T2, T3, T7 (result ABORTED); its real-time factor during the goal was 0.82.

## Post-review corrections (verification review; earlier entries kept as written)

- **Harness differences r01 → r02 (the entry above said "only"; the full list):** `--nav-only` also sets the warm-up to 12 s
  (20 s in r01), sets `T_m` to None for the status bar, uses different phase labels, waits `spin_until(T_m + 6)` instead of
  running the two rotations, and the GUI-exit wait is a loop of up to 12.5 s (0.5 s before). r02 is therefore **not a matched
  comparison** to r01 (no rotation, shorter uptime, empty fault schedules); it only shows that this goal can SUCCEED in this
  setup. The cause of r01's abort remains unknown.
- **Flicker at stamp 44.319:** the monitor's clock was about 0.06 s ahead of the newest IMU stamp the recorder had received at
  that wall time (recorder IMU wall 11133.2619 / 11133.2686 for stamps up to 44.256, monitor records at 11133.2628 and
  11133.2696 with stamp 44.319). Delayed delivery, a `/clock` or simulator stall, or a monitor or recorder scheduling stall
  all fit; the cause is **ambiguous**. The r02 record at 26.151 is probably start-up behaviour.
- **Timing sanity check (added):** every harness event wall time equals the wall time of the same simulation time in the
  recorded `/clock` series (difference ≤ 0.1 s, except `goal_result`, 1.5 s, where a 1.49 s arrival gap of `/imu` occurs at the
  end of the run), so frame times in `*_frames.csv` map to simulation time through `raw.clock_series`.
- **Tool provenance:** `analyze.py` and `session_run.py` hashes at the end of the task are in `run/tools_sha256_final.txt`;
  the r01-time hashes in `run/tools_sha256_at_r01.txt` show `analyze.py` before the `--nav-only` edit. That `analyze.py` was
  written before r01's data was opened rests on this session's own record and cannot be proven from the files; the hash log
  is self-recorded.
- Correction to the line above in the doc: the wall-time IMU arrival gaps of the recorder during Phase 1 of r01 were checked against
  the first `segment_start` (segment A); one gap of 0.124 s exists at sim about 45.2 s (an earlier check of mine used segment B's
  start by mistake and wrongly found none).

> **Publication-safe copy of results/task6_7/PREREGISTRATION.md (prepared for publication, 2026-11-28). Names of local development tools and review roles were replaced by neutral descriptions, local paths were shortened and lines about local development-tool files were omitted; scientific content, data and decisions are unchanged. Original SHA-256 0580a31319226bdad838153c5ca4d0ddde73d0283b65897ef5a7b177b5b6e599, kept in the local evidence archive.**

# Task 6.7 pre-registration: watchdog configuration validation and safety regressions

Written 2026-10-17 before any source change and before any measured run of this task. Simulation only; nothing here is a
real-world safety guarantee. Earlier pre-registrations (`results/task6/`, `results/task6_1/`) are not changed.

## 1. Defects addressed (from the Task 6.3b audit)

1. `timeout` has no upper bound: a very large finite value (e.g. `1e9`) passes validation and disables the watchdog.
2. The parse flag of `sdf->Get<double>(...)` is ignored, so malformed text may be accepted or replaced by a default.
3. A positive `timeout` below 0.5 ns rounds to 0 ns, and the `CommandWatchdog` constructor then throws inside
   `Configure` (found while preparing this task; not yet run; effect expected: uncaught exception in the Gazebo server).
4. No automated test covers fail-closed, the no-watchdog negative control, or the collision-monitor kill.

## 2. Timeout bounds and their basis

Measured or configured values (sources in brackets):

| Quantity | Value |
|---|---|
| Default watchdog timeout T | 0.25 s [model SDF] |
| Command producers | 20 Hz, nominal period 0.05 s [controller, smoother, test source] |
| Largest forwarded-command gap during a Nav2 goal | 0.081 s [`wd_goal_04`, `s4_goal`; idle machine] |
| Nav2 velocity limit / smoother deceleration | 0.15 m/s, 0.5 rad/s / 0.5 m/s², 1.0 rad/s² [`nav2_params.yaml`] |
| Smoother command-freshness timeout | 0.5 s [`velocity_smoother.velocity_timeout`] |
| DiffDrive caps / deceleration limits | 0.46 m/s, 1.9 rad/s / 1 m/s², 2 rad/s² [model SDF] |
| Collision monitor approach horizon | 1.2 s (`time_before_collision`) [`nav2_params.yaml`] |
| Measured stop at 0.2 m/s, T = 0.25 s | kill → zero 0.237–0.249 s; travel after the kill 0.068–0.072 m [`wd_plant_01..05`, `s4_wd_plant`] |

Model (matches the measurement: 0.2 × 0.25 + 0.2² / 2 = 0.07 m): after the last command, the held command acts for
T, then DiffDrive decelerates at its limit. Stop time T + v/a, travel v·T + v²/(2a).

Constraints on the maximum timeout `T_max`:

- **C1, layering.** The watchdog is the actuator-side backstop for the smoother, collision monitor and bridge. It
  should never be slower than the upstream freshness timeout it backs up (smoother 0.5 s). Then `T_max ≤ 0.5 s`.
- **C2, stop time inside the collision-monitor horizon.** The collision monitor keeps the commanded motion at least
  1.2 s from a predicted collision. If it dies, the held command continues for T, then braking. For the worst
  command DiffDrive accepts (0.46 m/s, deceleration 1 m/s²), `T + 0.46 ≤ 1.2` gives `T_max ≤ 0.74 s`.
- **C3, false-trip margin** (constrains the default, not the maximum): `T ≥ 3 × 0.081 s` was met by 0.25 s
  (3.1×). A shorter T trips the watchdog in normal operation, which is fail-safe but stops the robot.

**Chosen:** `T_max = 0.5 s` (C1 binds; C2 holds with 0.24 s spare). Worst cases at `T_max`:

- at the Nav2 limit of 0.15 m/s: 0.086 m travel and 0.65 s stop time;
- at the DiffDrive cap of 0.46 m/s: 0.336 m and 0.96 s.

These are model predictions, not measurements.

**Minimum:** `T_min = 0.01 s`, so a timeout covers at least three 3 ms physics steps and never rounds to 0 ns. This
is a resolution guard, not a safety bound. Values between 0.01 s and about 0.1 s are accepted but would trip in
normal operation (C3).

**Default unchanged:** 0.25 s.

## 3. Validation rules (implemented in a pure, unit-tested function)

| Parameter | Required | Rule |
|---|---|---|
| `timeout` | **yes** | strict decimal number, locale independent, whole text consumed apart from surrounding whitespace; finite; 0.01 ≤ T ≤ 0.5 s |
| `output_topic` | yes | non-empty, valid gz topic |
| `input_topic` | no (default `/cmd_vel`) | if present: non-empty, valid gz topic |
| `status_topic` | no (default `/cmd_vel_watchdog/status`) | if present: non-empty, valid gz topic |
| `zero_repeat_period` | no (default 0.1 s) | if present: strict number, finite, 0.01 s ≤ value ≤ `timeout` (a lost zero is re-sent within one more timeout) |
| `status_period` | no (default 0.5 s) | if present: strict number, finite, 0.01 s ≤ value ≤ 10 s (diagnostics only) |
| any parameter | — | at most one occurrence; unknown child elements are rejected (a typo must not silently fall back to a default) |
| topics | — | input, output and status pairwise different after normalisation |

An explicitly present but invalid value is never replaced by a default.

**Initialization failure:** the plugin logs every violation at error level, advertises nothing, subscribes to nothing
and does nothing in `PreUpdate`. DiffDrive then receives no command, and the robot cannot be driven (fail closed). The
status topic is silent. Any exception in `Configure` is caught and handled in the same way.

## 4. Tests

**Unit (gtest):** every row of §3, including valid boundaries (0.01, 0.5, repeat = timeout); just outside (0.0099,
0.5001); 0; negative; NaN; ±inf; `1e9`; `0.25s`; `abc`; empty; whitespace; `+0.25` / `.25` / `1e-1` (accepted as
numbers); duplicates; unknown elements; missing required elements; equal topics; the current model configuration
(accepted, values unchanged).

**Simulation (`watchdog_experiment run --mode failclosed --variant <v>`; each in its own launch):** a test source
publishes 0.2 m/s on `/cmd_vel` for 3 s of sim time.

| Variant | Model change | Expected |
|---|---|---|
| `invalid_config` | `<timeout>-1</timeout>` (Task 6.1 name kept) | fail closed |
| `malformed_timeout` | `<timeout>0.25s</timeout>` | fail closed |
| `oversized_timeout` | `<timeout>1e9</timeout>` | fail closed |
| `missing_timeout` | `<timeout>` element removed | fail closed |
| `missing_plugin` | plugin filename that does not exist | fail closed |
| `valid_control` | none (same temporary-copy path) | **moves** (positive control of the trial itself) |

Checks for the fail-closed variants: F0–F3 as in Task 6.1 Amendment 2, plus **F4**: no message on the watchdog status
topic. F3's pattern is `invalid configuration` for the four configuration variants. For `valid_control`:

- **M0:** commands reached gz `/cmd_vel`;
- **M1:** ground-truth displacement ≥ 0.3 m (half of 0.2 m/s × 3 s);
- **M2:** messages on `/cmd_vel_guarded` > 0.

O3 (plugin loaded iff expected) applies to every variant; it is expected to load for `valid_control` only.

**Other simulation modes:**

- `control`: the no-watchdog model, isolated in its own time-bounded launch; C1/C2 as in Task 6.1.
- `chain`: Nav2 input kill, then collision-monitor SIGKILL while moving at 0.15 m/s; Q and P checks as in Task 6.1.
- `plant` and `smoother`: as in Task 6.1.

All motion checks use Gazebo ground truth and wheel joint velocities through gz-transport, not ROS command topics.

**Pre-fix sensitivity runs (expected to fail, labelled `prefix_*`).** Before the plugin change, run `malformed_timeout`
and `oversized_timeout` once each against the currently installed plugin. Expectation: the robot moves (F1/F2 fail).
This shows the trial detects the defect. These runs are evidence of the old behaviour, not of the fix.

## 5. Final measured campaign (after the last source change; no automatic retries)

| Runs | Count |
|---|---|
| `failclosed`: each of the five fail-closed variants | 3 each |
| `failclosed --variant valid_control` | 3 |
| `control` | 3 |
| `chain` | 3 |
| `plant`, `smoother`, Nav2 `goal` | 1 each |
| full `colcon test` suite | 1 |

- Pass: every check of the run passes, the run has no error, and cleanup succeeds.
- Shutdown follows the existing assertions: for Nav2 crash runs, the deadlocked lifecycle manager may be ended by
  fix c, and nothing else may escalate.
- A failing or erroring run is kept and reported. It is not replaced, except by a declared amendment.
- Source identity and the plugin SHA-256 are recorded in every result file (`source` block) and before/after the
  campaign.

## Amendments

**Amendment 1 (2026-10-17 ≈16:30, after the pre-campaign Gazebo safety review review and the development runs in
`dev/` and `prefix/`; before any campaign run; no bound changed).**

1. **Topics (auditor C1, confirmed by measurement).** A probe against the installed gz-transport 13 showed:
   - `cmd_vel`, `/cmd_vel` and `/cmd_vel/` resolve to the same fully qualified topic;
   - `AsValidTopic` repairs invalid names (`/cmd vel` → `/cmd_vel`, `//cmd_vel` → `cmd_vel`);
   - `IsValidTopic` accepts tab and newline.

   So `input_topic=cmd_vel_guarded`, `output_topic=/cmd_vel_guarded` passed the string check. The watchdog would then
   subscribe to its own output and never time out. New rule: a topic must be valid as written (no repair; no whitespace
   or control characters). Distinctness is decided on the fully qualified names (`gz_topic.hpp`, unit-tested against
   gz-transport in `test_gz_topic.cpp`).
2. **Defaults (I1).** A default `zero_repeat_period` (0.1 s) must satisfy the same bound `≤ timeout`. A `timeout`
   below 0.1 s therefore needs an explicit `zero_repeat_period`.
3. **`valid_control` (I2).** It now gets the same readiness wait for the status topic and the same O2 routing check
   as the default model.
4. **O3 evidence (I4).** O3 now decides "loaded" from watchdog status messages over gz-transport. The log line is
   recorded but not used, because gz stdout is lost when gz is SIGKILLed (`prefix/prefix_oversized_timeout`). F3 uses
   the error-level line on stderr.
5. **Two verdicts per run (C2).** Each run is reported with:
   - (a) a **safety verdict**: every F/M/O/C/P/Q/R check of the run passes and the run has no error;
   - (b) a **shutdown verdict**: `shutdown_ok`.

   The known upstream Gazebo service-stop hang (`docs/STABILITY.md` §3, second mode) is a pre-declared shutdown
   class, assigned only when all of these hold:
   - `gz_stop.reply` is `data: true` and `gz_stop.exited` is false;
   - the only escalated or killed process is `gz`;
   - every safety check passed.

   A run in this class has a passing safety verdict and a **failing** shutdown verdict. It is counted and reported,
   not replaced and not retried. The pytest tests keep the strict shutdown assertion, so such a hang fails the suite
   and is reported as such. The campaign sets `RAR_HANG_DIAG_DIR` (process and thread states, no shim, no backtraces).
6. Because of 1–4, the plugin and harness changed after the dev and pre-fix runs. Those runs are development evidence
   only.
7. **New fail-closed variant `aliased_topics`:** `<input_topic>/cmd_vel_guarded/</input_topic>`, the output topic with a
   trailing slash. Expected: fail closed, with checks F0–F4 and O3 as for the other configuration variants. In the
   campaign it is run 3 times, like the others.
   - This shows rejection through the real SDF path, not stale-command stopping.
   - With the old binary it would also not move the robot: the source's `/cmd_vel` would have no consumer. Only F2
     and F4 would differ.
   - The hazard it guards against needs a publisher on the guarded topic, and that is not simulated.
8. **Reading the fail-closed results (auditor I5).** These trials test the configuration-rejection policy, not the
   stopping of a stale command. The pre-fix runs show that the old binary accepted `0.25s` (as 0.25) and `1e9`. The
   0.58 m they moved is a live source driving a watchdog that was working: the hazard of a held stale command with
   `1e9` was not exercised.

# Task 6.1 — Actuator-side command watchdog: pre-registration

Written 2026-10-16, before any measured Task 6.1 run (the measured runs start after this file is saved; run IDs below).
The SHA-256 of this file is stored in every result JSON (`prereg_sha256`). The repository is not committed between
writing and running, so ordering rests on file timestamps (`batch_start.txt`) and that hash, as in Task 6.
Tolerances are mirrored in `src/rar_sim_bringup/rar_sim_bringup/watchdog_checks.py` (`WD`, constants) and evaluated by
`watchdog_experiment.py`; a unit test pins the SDF timeout and DiffDrive acceleration limits to those constants.
Changes after seeing measured data go under "Amendments" and are labelled EXPLORATORY; failed checks stay failed.

## 1. System under test

- `ros2 launch rar_sim_bringup sim_headless.launch.py` (plant scenarios) or `nav2_headless.launch.py` (Nav2 scenarios).
- Default model `models/turtlebot3_waffle_rar.sdf.xacro` = Task 5 model (IMU fixed, wheel_separation 0.288) + the
  `rar_gz_watchdog::CmdVelWatchdog` system. Path: ROS `/cmd_vel` → `ros_gz_bridge` → gz `/cmd_vel` → watchdog (inside
  the `gz sim` process) → gz `/cmd_vel_guarded` → DiffDrive.
- Watchdog: timeout **T = 0.25 s of simulation time**, zero repeated every 0.1 s while stale, status on
  `/cmd_vel_watchdog/status`. Physics step Δ = 3 ms. DiffDrive limits: |a_lin| ≤ 1 m/s², |a_ang| ≤ 2 rad/s².
- Negative control and Stage 5 model: `turtlebot3_waffle_imu_sep288.sdf.xacro` (same robot, no watchdog; DiffDrive
  reads gz `/cmd_vel` directly).

**Why T = 0.25 s.** All command producers publish at 20 Hz (controller_server, velocity_smoother, `rar_move`, the test
source): T = 5 nominal periods, so one or two lost or late messages do not stop the robot. T is half the smoother's
`velocity_timeout` (0.5 s), so for any loss downstream of the smoother the actuator bound is the tighter one. Worst-case
travel before the zero at the fastest approved command (0.2 m/s, `rar_move` limit) is 0.05 m.

## 2. Observation layers (kept separate)

| Layer | Source | Clock |
|---|---|---|
| Command publication | ROS `/cmd_vel` (and `/cmd_vel_nav`, `/cmd_vel_smoothed` under Nav2), rclpy observer | gz clock at receipt |
| Command at the watchdog input | gz `/cmd_vel` (bridge output), gz-transport observer | gz clock at receipt |
| Command received by the actuator | gz `/cmd_vel_guarded`, every message stamped by the watchdog with the sim time of the step that issued it, plus its reason (`input`, `timeout`, `repeat`, …) and the watchdog's last-input time | watchdog stamp |
| Applied wheel actuation | gz `/joint_states` wheel joint velocities (physics state) | message stamp |
| Robot motion | Gazebo ground truth, `/world/default/dynamic_pose/info` model pose | message stamp |

All plant-side observations use gz-transport directly and survive a crash of the bridge. A zero on a ROS topic is never
accepted as a stop: stop checks use wheel velocities and ground truth.

Definitions: `t_kill` = observer sim time when SIGKILL is sent; `t_zero` = stamp of the first zero command on
`/cmd_vel_guarded` with stamp ≥ `t_kill` − 0.05 s; `t_wheel_still` / `t_gt_still` = first time from which the wheel
speeds (both ≤ 0.05 rad/s) / GT rates (planar ≤ 0.01 m/s and |yaw rate| ≤ 0.02 rad/s, 0.1 s differences) stay below the
limit until the end of the observation; residuals = GT displacement and |Δyaw| from `t_zero` (or `t_kill`) to the end.

## 3. Criteria

v, w = command in force at the kill; b = v/a_lin + |w|/a_ang (braking time); D_lin = 1.5·v²/(2·a_lin) + 0.01 m,
D_ang = 1.5·w²/(2·a_ang) + 0.02 rad (kinematic braking distance + 50 % + physics allowance).

**P — stop produced by the actuator watchdog** (source, bridge, velocity_smoother or collision_monitor SIGKILL)

| ID | Check | Pass condition |
|---|---|---|
| P1 | Validity: the plant really moved | GT mean speed over the 0.5 s before the kill ≥ 0.9·v and yaw rate ≥ 0.9·\|w\| with the sign of w |
| P2 | Zero comes from the watchdog | reason of the first zero = `timeout` |
| P3 | Detection | `t_zero` − (watchdog last-input time) ∈ [T, T + Δ] |
| P4 | Independent cross-check | \|(`t_zero` − last input seen by the observer) − T\| ≤ 0.06 s |
| P5 | Command loss → zero actuation | `t_zero` − `t_kill` ≤ T + 0.10 s (one source period + 0.05 s) |
| P6 | Wheels stop | `t_wheel_still` − `t_zero` ≤ b + 0.10 s |
| P7 | Robot stops and stays stopped | `t_gt_still` − `t_zero` ≤ b + 0.30 s, and ≥ 2 s still before the end |
| P8 | Residual after the zero | ≤ D_lin and ≤ D_ang |
| P9 | Residual after the loss | ≤ v·(T + 0.10) + D_lin and ≤ \|w\|·(T + 0.10) + D_ang |
| P10 | No unexpected command | no non-zero message on `/cmd_vel_guarded` after `t_zero` |
| P11 | No creep | GT ≤ 0.005 m and ≤ 0.01 rad over the last 2 s |
| O1 | Single owner during the trial | ROS `/cmd_vel`: exactly one live publisher (the test source, or `collision_monitor` under Nav2), one subscriber (`ros_gz_bridge`); gz `/cmd_vel` and `/cmd_vel_guarded`: exactly one publisher each. Killed test sources that linger in the DDS graph are listed as ghosts, not counted |

Resulting limits at the tested commands: 0.2 m/s → P5 0.35 s, P6 0.30 s, P7 0.50 s, P8 0.040 m, P9 0.110 m;
±1.0 rad/s → P6 0.60 s, P7 0.80 s, P8 0.395 rad, P9 0.745 rad; 0.5 rad/s → P8 0.114 rad; 0.15 m/s → P8 0.027 m.

**Q — Nav2 input publisher lost, live smoother** (`cmd_vel_nav` source SIGKILL at 0.15 m/s): the smoother must ramp to
zero (decel 0.5 m/s², 1 rad/s²; the watchdog keeps receiving the smoother's output and is not expected to act first).
Q1 = P1; Q2 `t_zero` − `t_kill` ≤ 0.05 + 0.5 + v/0.5 + \|w\|/1.0 + 0.10 s (= 0.95 s); Q3 GT still ≤ b + 0.30 s after
`t_zero` and stays still ≥ 2 s; Q4 residual after the loss ≤ v·0.65 + 1.5·v²/(2·0.5) + 0.01 m (= 0.141 m) and the
analogous angular bound; Q5 = P10; Q6 = P11; O1 as above.

**R — resume.** After a watchdog timeout, a new source at 0.5 rad/s: R1 GT yaw rate ≥ 0.9·w within 1.5 s of its first
command reaching the watchdog input; its own loss is then a full P-trial.

**C — negative control** (no-watchdog model, source SIGKILL at 0.2 m/s): C1 at the end of a 4 s observation the GT
speed is still ≥ 0.9·v (the test discriminates); C2 no `/cmd_vel_guarded` zero exists.

**O — per launch.** O2 (watchdog model): `gz topic -i` shows `/cmd_vel_guarded` published only by the process that
publishes the watchdog status and subscribes to gz `/cmd_vel`, and gz `/cmd_vel` published by exactly one other process
(the bridge). O3: the launch log shows the watchdog loaded iff the model contains it.

**N — ordinary navigation** (`rar_nav2_experiment --mode goal`, all Task 6 gates unchanged): N1 non-zero Nav2 commands
reached `/cmd_vel_guarded`; N2 zero watchdog timeouts between goal send and result; N3 the last `/cmd_vel_guarded`
message after the result is zero and no non-zero one follows later than 1 s after the result.

**X — explicit stop, Stage 5** (`rar_move --stop`, no-watchdog model unless stated, robot turning at 0.5 rad/s with no
live publisher). Success = exit 0 is allowed only if every matched subscriber acknowledged the zeros and wheel odometry
then shows |v| ≤ 0.005 m/s, |w| ≤ 0.01 rad/s for 0.5 s of sim time within 3 s.
X0 the robot was turning (GT ≥ 0.9·w) when `--stop` started; X1 exit 0; X2 a zero reached the DiffDrive input (gz
`/cmd_vel`); X3 GT still ≤ b + 0.30 s (= 0.55 s) after that zero and stays still ≥ 2 s; X4 exit 0 only if GT was still at
the helper's exit. Negative trials: X5 (watchdog model, source still publishing 0.5 rad/s) exit 8; X6 (no-watchdog model,
bridge SIGKILLed) exit 3 (no `/clock`, which also comes through the bridge) or 7 (delivery not confirmed); X7 the robot is
in fact still moving at the end (so the non-zero exit is the correct answer).

**D — shutdown and cleanup (every run).** SIGINT to the launch group. Required in every run: no leftover `gz sim`, no live
process group, no stray world file. A clean launch log (no unexpected exit, no escalation) is required for runs without a
Nav2 node crash; after a Nav2 node SIGKILL the known Task 6 `lifecycle_manager` SIGINT/SIGTERM hang is recorded, not
counted as a pass.

## 4. Runs (sequential, idle machine, one launch each)

| Run IDs | Mode | Trials per run | Critical trials in total |
|---|---|---|---|
| `wd_plant_01..05` | plant | fwd 0.2 m/s; rot +1.0; rot −1.0; resume (2 stale stops at +0.5 + R1); bridge SIGKILL at 0.2 m/s | 5 × each; 10 resume stops |
| `wd_control_01..02` | control | source SIGKILL at 0.2 m/s, no watchdog | 2 |
| `wd_smoother_01..05` | smoother | velocity_smoother SIGKILL at +0.5 rad/s | 5 |
| `wd_chain_01..05` | chain | `cmd_vel_nav` source SIGKILL at 0.15 m/s (Q); then collision_monitor SIGKILL at 0.15 m/s (P) | 5 + 5 |
| `wd_goal_01..03` | `rar_nav2_experiment --mode goal` | Task 6 A/B/C + N1–N3 | 3 |
| `wd_stop_plant_01..03` | stop / plant | delays (wall, after the source loss) 0.0+1.0, 0.3+2.0, 0.0+3.0 s | 6 |
| `wd_stop_nav2_01..02` | stop / nav2 | smoother SIGKILL, then `--stop` after 1.0 / 4.0 s (during the lifecycle reaction) under Nav2 load | 2 |
| `wd_stop_competing_01`, `wd_stop_no_bridge_01` | stop | negative trials | 2 |

Speeds: plant trials use the `rar_move` limits (0.2 m/s, 1.0 rad/s), the fastest commands any project tool may issue; Nav2
trials use the configured Nav2 operating limits (0.15 m/s, 0.5 rad/s). DiffDrive's own limits (0.46 m/s, 1.9 rad/s) are
not an approved operating point and are not tested. Physics is deterministic, so repetitions mainly test the harness,
discovery timing and process handling, not physical variability.

## 5. Exploratory runs before this file (`results/task6_1/exploratory/`, not evidence)

`explore1` (plugin load, topic graph, observer clock = every 3 ms step; its `ros2 run` kill hit only the wrapper, so it is
no stop test), `explore_plant_01..04`, `explore_control_03`, `explore_smoother_01`, `explore_chain_01`,
`explore_stop_*` and `explore_graph`. They found harness defects, not threshold changes: (1) the ownership snapshot used
the slow `gz topic -i` CLI between drive and kill and extended the drive by ~6 s, so in `explore_plant_01` the robot hit a
pillar (P1 caught it); (2) the first gz `topic_info()` call blocks 2 s; (3) the observer's ROS graph can lag a new
publisher, hence the 3 s zero-velocity lead-in during which ownership is confirmed; (4) killed sources stay in the ROS
graph for tens of seconds (DDS lease); (5) R1 was measured from the match instead of the first command; (6) the no-bridge
`--stop` crashed with a traceback (fixed in `manual_motion.py`) and then exited 3, so X6 accepts 3 or 7 (decided before
any measured run); X0 was added. The numeric thresholds in §3 were written into `watchdog_checks.py` before the first
exploratory run and were not changed.

## Amendments

**Amendment 1 (2026-10-16 11:30, after the batch; no criterion changed).** `wd_chain_02` never ran a trial: Nav2's
navigation lifecycle manager did not become active within 120 s (`collision_monitor` logged "failed to send response to
/collision_monitor/change_state (timeout)" while being configured; `launch_wd_chain_02.log:276`). That run is kept and
reported as a readiness failure (an intermittent Nav2 bring-up defect, not a pass). One replacement run, `wd_chain_06`,
with the same mode and criteria, is added so that the chain scenarios reach the planned 5 trials. The hash of this file
therefore changes for `wd_chain_06` only; every other run hashed the version without this amendment.

**Amendment 2 (2026-10-16 ~11:45, after the independent review; written before these runs; no earlier criterion changed).**
The review found two claims without evidence. They are tested as follows.

*(a) Fail-closed claim.* `wd_failclosed_invalid_01` uses the watchdog model with `<timeout>-1</timeout>`;
`wd_failclosed_missing_01` uses it with a plugin filename that does not exist. In each launch a source publishes 0.2 m/s
on `/cmd_vel` for 3 s of sim time. Checks:

| ID | Check |
|---|---|
| F0 | commands reached gz `/cmd_vel` |
| F1 | ground-truth displacement ≤ 0.005 m and rotation ≤ 0.01 rad over the window |
| F2 | no message on `/cmd_vel_guarded` |
| F3 | the launch log reports the defect |

*(b) False-trip margin.* The goal harness now records the maximum gap between commands forwarded by the watchdog while a
goal is active. `wd_goal_04` is one additional goal run that measures it. This is **informational**: no pass limit is set
beyond N2 (no timeout).

These runs and the second full test suite use the rebuilt plugin. Its two changes after the measured batch affect
teardown and robustness, not runtime behaviour:

- the transport node is now declared last, so it is destroyed first;
- a never-set guard was added in the repeat branch.

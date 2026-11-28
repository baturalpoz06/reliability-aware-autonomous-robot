# Task 11B pre-registration (written before any Task 11B simulation run)

Source under test: `velocity_limiter.py`, `velocity_limiter_node.py`, `launch/nav2_enforced.launch.py` (OPT-IN) with the
unchanged Task 11A supervisor (`f8bebe4855cd` + limiter files; fingerprint recorded per run). Thresholds unchanged:
supervisor (Task 11A defaults), limiter decision timeout 0.25 s, envelopes NORMAL 0.15 m/s / 0.5 rad/s, DEGRADED
0.075 / 0.25. Two sessions at most, each run once; a failed check is reported, not re-run.

Common setup: `nav2_enforced.launch.py start_reliability_nodes:=false` (the unchanged `nav2_headless` plus one node-targeted
remap `collision_monitor:cmd_vel_smoothed → cmd_vel_limited`); monitor, supervisor and limiter started as separate
processes by the harness (so each can be killed). Test commands are published on `/cmd_vel_nav` (the existing
smoother-input injection convention) at 20 Hz of simulation time; nothing else publishes motion. Recorded: `/cmd_vel_nav`,
`/cmd_vel_smoothed`, `/cmd_vel_limited`, `/cmd_vel`, the actuator input `/cmd_vel_guarded` (gz, with the watchdog's
reason), Gazebo ground-truth pose, supervisor decisions, limiter status, monitor diagnostics, and the topic graph.
Speeds: ground truth (GT) differentiated over 0.25 s windows.

## Session A `t11b_a01` (decision mapping; start (−2.0, −0.5, 0))

Decisions come from a supervisor on the **faulted** stream (`sensor_health_demo`: faults only on `/rar_fault/*`; the
robot's Nav2 and Collision Monitor use the live sensors). A second, unconnected supervisor watches the live stream
(false-alarm record). Times relative to T0 (simulation):

| t (s) | Command on /cmd_vel_nav | Fault on the faulted stream |
|---|---|---|
| 0–5 | v = 0.10 m/s | odometry corrupt 2.0–3.0 |
| 8–22 | ω = +0.5 rad/s | IMU bias +0.10 rad/s 10.0–14.0 |
| 24–34 | ω = +0.5 rad/s | LiDAR drop 26.0–28.0 |

- **A1 NORMAL:** GT speed 0.10 ± 0.01 m/s over 1.0–2.0; GT yaw rate 0.50 ± 0.03 rad/s over the last 1.5 s before the
  IMU-bias DEGRADED decision.
- **A2 DEGRADED:** GT yaw rate 0.25 ± 0.03 rad/s from 0.5 s after the DEGRADED decision until the bias ends; limiter output
  |ω| ≤ 0.25 + 1e-6 whenever its envelope is DEGRADED or RECOVERY_PENDING; GT yaw rate ≤ 0.28 rad/s from the bias end until
  0.5 s after the first NORMAL decision following it (no early restoration).
- **A3 STOP:** for both STOP events (odometry, LiDAR) the limiter publishes zero within 0.10 s (wall) of receiving the STOP
  decision; the actuator input is zero within 0.30 s (simulation) of that; the robot is at rest (GT < 0.01 m/s and
  < 0.02 rad/s) within 1.0 s (simulation). The additional stopping distance / angle after the decision is reported.
- **A4 RECOVERY after STOP:** from the fault end until the first NORMAL decision, every actuator command is zero and the
  robot stays at rest while commands keep arriving; motion resumes within 1.0 s after the NORMAL decision if a command is
  still present (LiDAR event; the odometry event's command ends at 5.0).
- **A5 graph:** `/cmd_vel_smoothed` is subscribed by the limiter and not by the Collision Monitor; `/cmd_vel_limited` has
  exactly one publisher (the limiter) and is subscribed by the Collision Monitor; `/cmd_vel` has exactly one publisher (the
  Collision Monitor); all four topics carry `geometry_msgs/msg/Twist`.
- **A6 latencies reported** (not gated): fault start → first non-healthy monitor record; monitor record → supervisor
  decision; decision receipt → limiter output; limiter zero → actuator zero → GT rest.
- **A7 false alarms reported:** decisions of the unconnected live-stream supervisor other than NORMAL after its first
  NORMAL (none expected).

## Session B `t11b_b01` (failures; start (−1.75, 0.0, 0), facing pillar (−1.1, 0))

Decisions come from a supervisor on the **live** monitor (the realistic configuration). Times relative to T0:

| t (s) | Command | Event |
|---|---|---|
| 0–7 | ω = +0.5 | SIGKILL supervisor at 3.0; restart at 7.0 |
| 8–19 | ω = +0.5 | SIGKILL limiter at 16.0 (after the restarted supervisor reached NORMAL); restart at 20.0 |
| 21–30 | ω = +0.5 | SIGKILL monitor at 23.0; restart at 26.0 |
| 31–40 | ω = +0.5 | world paused 3 s of wall time at about 33.0, then resumed |
| then | turn back to yaw 0 (closed loop on GT, ≤ 0.4 rad/s), then v = 0.10 m/s for at most 8 s toward the pillar | Collision Monitor test |

- **B1 supervisor loss:** limiter output zero within 0.6 s (wall) of the kill; actuator zero and GT rest (< 0.02 rad/s)
  within 1.0 s (simulation) of the first zero; no non-zero actuator command later than 1.0 s after the kill until the
  restarted supervisor is NORMAL; motion resumes only after it is NORMAL.
- **B2 limiter loss:** no `/cmd_vel_limited` and no non-zero `/cmd_vel` after the kill; the watchdog applies zero
  (`timeout`) within 0.5 s (simulation) of the last `/cmd_vel`; GT rest within 1.0 s (simulation) after that; no stale
  non-zero command is applied longer than 0.5 s (simulation).
- **B3 diagnostics loss:** supervisor STOP (`DIAGNOSTICS_STALE`) within 0.8 s (wall) of the kill; limiter zero; GT rest within
  1.5 s (wall) of the kill.
- **B4 clock stop:** supervisor STOP within 0.8 s (wall) of the last clock change; after the resume no non-zero actuator
  command before the supervisor is NORMAL again.
- **B5 Collision Monitor after the limiter:** while the limiter forwards 0.10 m/s (NORMAL), the Collision Monitor reduces
  the actuator command to zero before contact; footprint–pillar clearance (GT, Task 7 method) stays ≥ 0.05 m.
- Shutdown outcome (including Gazebo C7-type teardown escalations) reported separately.

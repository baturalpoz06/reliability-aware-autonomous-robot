# Task 9 Stage 1: evidence review (before any Task 9 measurement)

Sources: `docs/STABILITY.md` (Task 6.2), `docs/NAV2_TASK8_1.md`, `_8_2.md`, `_8_3.md`, the Task 8.2/8.3 suite copies
(`results/task8_2/suite/`, `results/task8_3/suite/`), `src/rar_sim_bringup/rar_sim_bringup/sim_process.py`, and the
installed `launch` (`launch/actions/execute_local.py`, `launch/launch_service.py`), `osrf_pycommon` and
`gz-sim` CLI (`cmdsim8.rb`). Labels: **observed** (in a stored log or file), **code** (read in source),
**hypothesis**.

## Harness shutdown path (code)

`SimSession.stop`: (1) `stop_gz_server`: `gz service /server_control {stop: true}` (CLI timeout 5 s, subprocess
timeout 10 s), then poll until no gz PID is "running" or 10 s; (2) `killpg(SIGINT)` to the whole group, wait 15 s;
(3) `killpg(SIGTERM)`, 5 s; (4) `killpg(SIGKILL)`, 2 s. `_running(pid)` treats a PID whose `/proc/<pid>/stat` state
is `Z` as **not running**. For a multi-threaded process this is the state of the thread-group **leader** only.

`ros2 launch` on SIGINT (code): logs `user interrupted with ctrl-c`, emits `Shutdown(due_to_sigint=True)`; every
still-running `ExecuteProcess` gets escalation timers (SIGTERM after `sigterm_timeout` = 5 s, SIGKILL 5 s later) and,
because stdin is not a TTY (`noninteractive`), its own forwarded SIGINT. So each child receives two SIGINTs (group
signal plus launch's), as noted in Task 6.2. Exit detection uses asyncio's `PidfdChildWatcher` (Python 3.12.3): a
child counts as exited only when the whole thread group has exited and is reaped.

`gz sim -s` (code, `cmdsim8.rb`): the server runs inside the Ruby CLI process (`Importer.runServer`), no fork.

## Classification of the 76 Task 8.2/8.3 suite launch logs (observed; script in `results/task9/tools/`)

| Pattern (gz relative to the harness SIGINT, from the launch log) | Launches | With escalation |
|---|---|---|
| gz exit logged before SIGINT | 48 | 0 |
| gz exit logged after SIGINT, launch sent gz a SIGINT | 20 | 3 |
| gz exit never logged, no SIGINT to gz logged (`task8_3` run 1 `startup_repeatability[0]`) | 1 | 1 |
| Nav2 launches (18 processes): gz exit logged right after SIGINT, no forwarded SIGINT logged | 7 | 0 |

- In runs whose result JSON records `gz_stop`, it says `exited: true` within ~0.5 s although the launch log shows the
  gz exit only after SIGINT (example `task8_3/suite/pytest_tmp_run1/test_defective_watchdog_fails_2`). **Hypothesis
  H1:** the harness's zombie-leader test declares exit while the gz process is still exiting; launch then logs the
  exit after the SIGINT that the harness sends immediately.
- The only recorded `gz_stop` with `exited: false` (`task8_3` run 2 `test_plant_stale_command_stops`): service reply
  `data: true`, gz still not gone after 10.1 s, then SIGINT, SIGTERM, SIGKILL. That is the service-stop teardown hang
  (Task 6.2 mode 2, C7) followed by a signal path that also failed.
- Week 1 tests (`startup_repeatability`, `test_default_model_rotation…`) do not record `gz_stop`, so their service
  outcome is unknown.

## Lingering `ros2 launch` (C3, observed)

`task8_2/suite/pytest_tmp_run1/test_collision_monitor_stops_r0`: `gz_stop` exited in 0.52 s; after SIGINT all 18
children logged `finished cleanly`; `ros2 launch` stayed alive until the harness SIGTERM (stop 15.98 s); the world file
(removed by an `OnShutdown` handler in `sim_headless.launch.py`) was left. Same symptom: Task 6.2 `s4_start_01`,
Task 8.1 `pillar_rot_42`. The stuck point inside launch is not recorded anywhere (**unknown**).

## Historical classes carried over (Task 6.2 evidence, not re-derived)

C4 manager deadlock after a killed node (gdb, 5/5); C5 Fast DDS SHM send stall (5 gdb captures, trigger unknown);
C6 shutdown SIGSEGV in `waypoint_follower` / `opennav_docking` (no backtrace); C7 gz `Server::~Server → join` with
system threads at a `Barrier` (1 gdb capture, plus symptoms); C8 gz SIGINT handler deadlocking in malloc (1 gdb capture).

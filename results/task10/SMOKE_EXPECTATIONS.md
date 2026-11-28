# Task 10A smoke-test expectations (written before run t10s_01)

One run of `results/task10/tools/smoke_fault_demo.py`: `sim_headless` (no Nav2) plus `sensor_health_demo.launch.py`.
Fault windows (simulation seconds, isolated `/rar_fault/*` topics only):

| Sensor | S (stale after) | P (period) | Dropout window | Corruption window |
|---|---|---|---|---|
| lidar | 0.5 s | 0.2 s | 20.0–23.0 | 34.0–36.0 |
| imu | 0.05 s | 0.005 s | 26.0–27.0 | 38.0–39.0 |
| odom | 0.15 s | 0.036 s | 30.0–31.5 | 41.0–42.0 |

Expected (A = 0.15 s allowance: 0.05 s wall evaluation period plus executor/transport jitter; latencies measured from the
window edges on the monitors' simulation clock):

1. Dropout: STALE with reason TIMEOUT, detection latency from window start in [S − P, S + A].
2. Corruption: INVALID with the sensor's problem code, detection latency from window start ≤ P + A.
3. Recovery: HEALTHY again, latency from window end ≤ 2P + A (k = 2 consecutive valid messages).
4. Independence: during each window only the faulted sensor leaves HEALTHY on the faulted monitor (the others are not
   checked per window here; their own windows do not overlap).
5. Live monitor (`/scan`, `/imu`, `/odom`): no non-HEALTHY status after its first HEALTHY.
6. Passivity: the five new nodes publish only `/diagnostics` or their `/rar_fault/*` topic (plus `/rosout`,
   `/parameter_events`); zero publishers on `/cmd_vel`.

A violated expectation is reported as such, not re-run away. A Gazebo shutdown escalation (Task 9 C7) is reported
separately from the functional result.

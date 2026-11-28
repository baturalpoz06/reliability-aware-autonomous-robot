| ID | Fault | Window | Detected | Latency (s) | Reasons | Recovery (s) | False-positive episodes |
|---|---|---|---|---|---|---|---|
| S0 | clean | – | – | – | – | – | 0 |
| S1 | IMU bias +0.02 (below tolerance) | (13.0, 17.0) | False | None | – | 0.0 | 0 |
| S2 | IMU bias +0.06 | (13.0, 17.0) | True | 0.5 | RESIDUAL_EXCEEDS_TOLERANCE | 0.5 | 0 |
| S3 | IMU bias +0.10 at rest | (6.0, 9.0) | True | 0.55 | RESIDUAL_EXCEEDS_TOLERANCE | 0.55 | 0 |
| S4 | odometry offset -0.10 | (21.0, 24.0) | True | 0.5 | RESIDUAL_EXCEEDS_TOLERANCE | 0.5 | 0 |
| S5 | IMU stuck while turning | (14.0, 16.0) | True | 0.2 | IMU_VALUE_FROZEN | 0.55 | 0 |
| S6 | IMU stuck at rest | (6.0, 8.0) | True | 0.2 | IMU_VALUE_FROZEN | 0.05 | 0 |
| S6b | IMU stuck at rest, frozen check disabled | (6.0, 8.0) | False | None | – | 0.0 | 0 |
| S7 | single spikes (IMU +5 at 15.0, odom +1 at 22.0) | – | – | – | – | – | 0 |
| S8 | 20 seeded single-sample IMU spikes of +-2 rad/s | – | – | – | – | – | 0 |

Clean-replay residual r = imu - odom (rad/s):
- rest (|odom wz| < 0.01): {'n': 654, 'mean': 9e-06, 'p50_abs': 5.5e-05, 'p99_abs': 0.000217, 'max_abs': 0.001979, 'over_tolerance': 0}
- turning (|odom wz| >= 0.01): {'n': 284, 'mean': -0.000129, 'p50_abs': 5.4e-05, 'p99_abs': 0.008836, 'max_abs': 0.009125, 'over_tolerance': 0}

| Sensor | Fault | S (s) | P (s) | Detected | Latency from window start (s) | From last good msg (s) | Recovery latency (s) |
|---|---|---|---|---|---|---|---|
| lidar | drop | 0.500 | 0.2000 | STALE (TIMEOUT) | 0.480 | 0.510 | 0.370 |
| lidar | corrupt | 0.500 | 0.2000 | INVALID (SCAN_TOO_MANY_NAN,SCAN_NO_USABLE_RANGES) | 0.170 |  | 0.370 |
| imu | drop | 0.050 | 0.0050 | STALE (TIMEOUT) | 0.050 | 0.055 | 0.010 |
| imu | corrupt | 0.050 | 0.0050 | INVALID (IMU_ACCEL_NONFINITE) | 0.000 |  | 0.010 |
| odom | drop | 0.150 | 0.0360 | STALE (TIMEOUT) | 0.140 | 0.154 | 0.040 |
| odom | corrupt | 0.150 | 0.0360 | INVALID (ODOM_POSITION_NONFINITE) | 0.030 |  | 0.040 |

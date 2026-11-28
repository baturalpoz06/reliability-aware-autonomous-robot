# Task 10B.1 videos

Simulation only. Details, verification numbers and limitations: `docs/TASK10B_1_MOTION_VIDEO.md`.

| File | What it shows |
|---|---|
| `t10b1_r02_rviz.mp4` | **Start here for the navigation goal.** RViz (map, costmaps, robot, laser scan, global plan in pink, the green goal arrow, Navigation 2 panel with distance remaining and ETA). The robot drives around a pillar to (−0.55, 0.55). Goal result SUCCEEDED, 0.098 m / 0.041 rad from the goal by Gazebo ground truth. |
| `t10b1_r02_gazebo.mp4` | the same run in the Gazebo 3D view (small white robot among grey pillars, fixed camera) |
| `t10b1_r01_gazebo.mp4`, `t10b1_r01_rviz.mp4` | the fault session: the robot turns in place at 0.5 rad/s (segment A: IMU bias on the isolated `/rar_fault/imu` stream, status bar turns red while the faulted stream is SUSPECT; segment B the same for an odometry offset), then a Nav2 goal that was **ABORTED** (planner action acknowledgement timeout, cause unknown) |
| `*_frames.csv` | per-frame `time.monotonic` capture times (same clock as the run JSON) |
| `*.png` | still frames (no status bar) |
| `gz_gui.config`, `rviz_view.rviz` | the Gazebo GUI layout and the RViz view (display only; the green marker topic `/rar_demo/goal_marker` is published by the harness only for the picture) |

The status bar is drawn from live data by the recorder; it is not evidence. One video second is about 0.7 s of simulation
time (real-time factor 0.71–0.76; the bar shows the exact simulation time). Play with any H.264 player (for example VLC,
or `ffplay` if installed; no ffmpeg binary was installed on this machine and none was added).

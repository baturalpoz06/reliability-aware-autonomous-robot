# Demonstration: Replay Dashboard, Live Mode and Video

Built in Task 14 from the specification in [`V2_DEMONSTRATION_SPEC.md`](V2_DEMONSTRATION_SPEC.md). Everything shown
is **recorded simulation evidence** (Gazebo Harmonic, TurtleBot3 sandbox world). The warehouse floor styling is a
**visual skin** over the recorded sandbox geometry: no run was executed in a warehouse world. Fault-exposed travel
is exposure, not harm. No real-world safety claim is made.

## 1. Recorded-replay dashboard

**Location:** `results/task14/demo/dashboard/index.html`. Self-contained, with no network dependencies. Data comes
from `data.js`.

```bash
python3 results/task14/demo/export_demo_data.py          # regenerate data.js from sealed runs (read-only)
xdg-open results/task14/demo/dashboard/index.html        # or open the file in any browser
```

Six comparisons, each pairing two recorded runs aligned at fault onset:
1. clean navigation, standard Nav2 vs V2;
2. odometry-topic loss, standard Nav2 vs V1;
3. temporary LiDAR loss, V1 vs V2;
4. permanent LiDAR loss, plain retry vs V2;
5. intermittent LiDAR loss, fixed vs adaptive hold;
6. supervisor loss, V1 vs V2.

**Each comparison shows:**
- the ground-truth trajectory, with the segment driven during a confirmed fault in red, and the goal;
- requested, limited, final and actual velocity;
- sensor health (LiDAR, odometry, IMU) and yaw-rate consistency;
- supervisor and mission-manager states;
- Nav2 goal accepted / aborted / succeeded markers;
- Collision Monitor stops and watchdog timeouts;
- the run's measured metrics (exposure, stop time, detection latency, goals, mission time);
- the comparative benchmark results from the generated summaries.

Every panel names its run ID, source fingerprint and evidence path. Playback: play/pause, 1×/2×/4× speed, scrub
slider on the simulation-time axis.

## 2. Live mode (ROS 2 telemetry)

```bash
source install/setup.bash
python3 results/task14/demo/live_bridge.py --port 8765        # in the ROS environment of a running system
# open http://127.0.0.1:8765/index.html?live=/stream
```

The bridge only observes; it publishes nothing to ROS. It streams pose (TF `map→base_footprint`, else `/odom`),
speed, the three velocity stages, the supervisor decision, the mission state and goal, and the monitor sensor
states. The page is badged **LIVE ROS TELEMETRY** and never mixes live data with recorded runs.

**Validation status:** the bridge was validated ROS-only (no Gazebo) with synthetic publishers: 26 events in 2.5 s
with the published values; dashboard page served. The dashboard logic was exercised headlessly in Node
(`results/task14/demo/tests/dashboard_smoke.js`): all comparisons over their full timelines, plus live mode.
In Task 14 no browser was available, so the page itself was not inspected then.

**Task 15 visual review (2026-11-28).** The page was rendered in headless Chrome (an existing Windows installation,
throwaway profile) at 1440×2050, 1920×1080, 1280×800 and 820×2400:
- all six comparisons rendered to the end of playback with no JavaScript error;
- play/pause, the 2× speed setting (0.5 s → +1.0 s of simulation time), the stop at the end of the range and the
  restart from −5 s were checked by driving the playback loop with synthetic timestamps;
- real-time animation smoothness was not assessed, because headless Chrome does not advance animation frames in
  real time;
- the Node smoke test was not re-run, because Node.js is not installed on this host.

Fixes made in Task 15:
- comparisons that pair runs from different campaigns now say so ("illustrative historical pairing");
- the V1 0/14 continuity figure is labelled historical;
- long state names wrap inside their tiles;
- the header no longer wraps at 1440 px;
- the live-mode goal count shows "–" instead of "undefined".

The video was re-rendered after fixing overlapping panel titles and legend text. It now carries the same cohort notes
and the historical labels.

## 3. Video

```bash
python3 results/task14/demo/render_video.py --fps 12      # → results/task14/video/rar_demo.mp4 (+ preview/)
```

The renderer draws matplotlib frames from the same exported data and encodes H.264 with OpenCV, so no ffmpeg is
needed. Structure: problem, architecture, clean navigation, the five fault comparisons, measured results (from the
generated summaries) and limitations. Playback speed-up is shown on screen. `preview/` holds key frames and a short
GIF for the README.

#!/usr/bin/env bash
# Task 12E: regenerate every analysis output from the sealed campaign (read-only over results/task12d/).
# Requires: python3 with numpy, scipy, matplotlib; the working tree at the frozen source (audit.json checks it).
# No ROS environment, Gazebo or network is needed. Runtime about 3 min (extract ~2 min).
set -euo pipefail
cd "$(dirname "$0")"
python3 extract.py      # audit.json, runs.jsonl, reanalysis_R3_M1_P_r02_DIAGNOSTIC.json
python3 stats.py        # summary.json, tables/cells.csv, tables/comparisons.csv, tables/key_tables.md
python3 episodes.py     # episodes.jsonl, episodes_summary.json (derived window-restricted halts)
python3 hostcond.py     # hostcond.json, tables/host_segments.md
python3 figures.py      # figures/*.png|svg, demo_candidates.json

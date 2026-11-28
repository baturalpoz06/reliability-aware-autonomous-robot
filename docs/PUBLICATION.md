# Publication Record

This document describes what the public repository contains, what is kept in a separate evidence archive, and
which files are publication copies of historical evidence.

## 1. What is published

- **Source and tests:** `src/rar_sim_bringup` (ROS 2 Python package: monitor, supervisor, limiter, mission manager,
  benchmark tooling, launch files, Nav2 configuration, robot model, maps, worlds) and `src/rar_gz_watchdog` (Gazebo
  system plugin, C++, with gtests). The published source is the final source, fingerprint `26b09326…` (103 files).
- **Documentation:** `README.md`, `docs/` (architecture, algorithms, preregistrations, methodology, demonstration,
  release readiness).
- **Benchmark evidence (Tasks 12–14), compact form:**
  - reports (`RESULTS.md`), generated summaries, tables and figures;
  - extracted per-run records (`runs.jsonl`);
  - plans, freeze records (`FROZEN_SOURCE.json`, `freeze.sha256`) and campaign checkpoints;
  - for every run: `result.json`, `analysis.json` (scorer output), `events.jsonl`, `stream_relay_counts.json`,
    `mission_events.jsonl` where present, and `MANIFEST.sha256`;
  - the full time series of two V1 runs: R1_M1_P_r03 (the dashboard's LiDAR-loss run) and R3_M1_P_r02 (the excluded
    run, with its diagnostic re-analysis). Regression tests read both.
- **Earlier task evidence:**
  - Tasks 3–8.3 in full, as tracked before;
  - Tasks 9–12C as reports, scripts, configurations, small summaries and figures.
- **Demonstration:** the replay dashboard (`results/task14/demo/dashboard/`, self-contained, data in `data.js`), the
  video, the GIF and key frames, and the Task 10B.1 clips.

## 2. What is kept in the separate evidence archive (not public)

A complete snapshot of `results/` as of 2026-11-28 (5548 files, 98 symbolic links) is kept in a local, compressed
evidence archive. It has not been uploaded anywhere.

| Item | Value |
|---|---|
| Archive | `rar_results_evidence_20261128.tar.xz` (82.5 MB, xz) |
| SHA-256 | `a7b9619da310f44a27db5ca7ff130bac64adf52529e773a341fd2abad011898c` |
| Inventory | per-file SHA-256 list of all 5548 files (`results_inventory.sha256`); all files verified after extraction |

**What only the archive holds:**
- per-run time series (`series.json`, 360 MB for the 230 benchmark runs; two of them are also published);
- launch logs;
- raw records of Tasks 9–12C;
- host-specific console output.

The per-run `MANIFEST.sha256` files in this repository list every file of each run, including the archived ones, so
an extracted archive can be checked against the public manifests.

## 3. Reproduction from the public repository alone, and with the archive

| Output | Public repository alone | Needs the archive |
|---|---|---|
| Unit and ROS-only tests (`RAR_SKIP_SIM=1 colcon test`) | yes (tests that need archived evidence skip) | – |
| Task 13 statistics (`stats_v2.py` on `runs.jsonl`) | yes | – |
| Task 14 statistics (`stats_t14.py` on `runs.jsonl`, `result.json`, host log) | yes | – |
| Task 12E statistics (`stats.py` on `runs.jsonl`) | yes | – |
| Dashboard and video rendering (`render_video.py` on `demo_data.json`) | yes | – |
| Per-run extraction (`extract.py`, `extract_v2.py`, `extract_t14.py`), Task 12E episodes and figures, dashboard data export | – | yes (`series.json`) |
| New simulation runs | yes (Gazebo Harmonic, ROS 2 Jazzy) | – (new runs, not the sealed ones) |

## 4. Publication copies of historical evidence

Historical evidence files are never edited in place. Where a historical file contained names of local development
tools or review roles, local temporary paths or lines about local development-tool files, the original was kept
unchanged (locally and in the archive), and a copy named `*.public.*` is published instead.

In the copies:
- tool and review-role names are replaced by neutral role descriptions;
- local paths are shortened;
- the affected lines, or the diff sections of such tool files, are omitted.

Scientific content, data and decisions are unchanged. Each copy starts with a note naming its original and the
original's SHA-256. Historical scripts and series runners refer to the original file names, which are in the archive.

| Original (archive) | Published copy | Original SHA-256 |
|---|---|---|
| `results/task6_2/xml_load_check.txt` | `results/task6_2/xml_load_check.public.txt` | `43c668accc140428…` |
| `results/task6_7/PREREGISTRATION.md` | `results/task6_7/PREREGISTRATION.public.md` | `0580a31319226bda…` |
| `results/task6_7/dev/pytest_watchdog_sim_dev_01.log` | `results/task6_7/dev/pytest_watchdog_sim_dev_01.public.log` | `d5b57861b1b09cc6…` |
| `results/task7/contact_control.py` | `results/task7/contact_control.public.py` | `df3a19507d6671b0…` |
| `results/task7/param_dump.py` | `results/task7/param_dump.public.py` | `b54929978b532669…` |
| `results/task8/contact_control.py` | `results/task8/contact_control.public.py` | `83a776f94be5ca09…` |
| `results/task8/suite_leftovers.txt` | `results/task8/suite_leftovers.public.txt` | `bb1ec727c0ec05ab…` |
| `results/task8_1/PREREGISTRATION.md` | `results/task8_1/PREREGISTRATION.public.md` | `1a51c405901218dd…` |
| `results/task8_1/footprint_grid_refine.py` | `results/task8_1/footprint_grid_refine.public.py` | `a5710cac80aaa6cf…` |
| `results/task8_2/PREREGISTRATION.md` | `results/task8_2/PREREGISTRATION.public.md` | `22d98b2366f99c18…` |
| `results/task8_2/footprint/wall_corner_model.py` | `results/task8_2/footprint/wall_corner_model.public.py` | `49cb28f1509cd6bc…` |
| `results/task8_2/footprint/wall_corner_model_r028_r030.py` | `results/task8_2/footprint/wall_corner_model_r028_r030.public.py` | `27b1c0dca2a322b0…` |
| `results/task8_2/m2_live_check.py` | `results/task8_2/m2_live_check.public.py` | `fc9923fa0f6a2710…` |
| `results/task8_2/stage1/PREREGISTRATION_amend1.md` | `results/task8_2/stage1/PREREGISTRATION_amend1.public.md` | `494baea865129938…` |
| `results/task8_2/stage1/PREREGISTRATION_v1.md` | `results/task8_2/stage1/PREREGISTRATION_v1.public.md` | `5dcdb319665bc219…` |
| `results/task8_2/stage1/git_diff_stat.txt` | `results/task8_2/stage1/git_diff_stat.public.txt` | `54c9e341c1a5ec6b…` |
| `results/task8_2/stage1/git_diff_tracked.patch` | `results/task8_2/stage1/git_diff_tracked.public.patch` | `30ce8a35dd3686fe…` |
| `results/task8_2/stage1/git_status.txt` | `results/task8_2/stage1/git_status.public.txt` | `2876c315f0241bc8…` |
| `results/task8_2/suite/leftovers_run2.txt` | `results/task8_2/suite/leftovers_run2.public.txt` | `26ee83c1d6e93625…` |
| `results/task8_3/PREREGISTRATION.md` | `results/task8_3/PREREGISTRATION.public.md` | `d17d2affa812b222…` |
| `results/task8_3/footprint/g3_reach_marked_exploratory.py` | `results/task8_3/footprint/g3_reach_marked_exploratory.public.py` | `cfc9016e946a8caa…` |
| `results/task8_3/stage_a/git_diff_tracked.patch` | `results/task8_3/stage_a/git_diff_tracked.public.patch` | `d81bdb4f1b3ed502…` |
| `results/task8_3/stage_a/git_status.txt` | `results/task8_3/stage_a/git_status.public.txt` | `2403057158dc0dda…` |
| `results/task9/PREREGISTRATION.md` | `results/task9/PREREGISTRATION.public.md` | `604e77c9b4affa47…` |
| `results/task10/tools/smoke_fault_demo.py` | `results/task10/tools/smoke_fault_demo.public.py` | `0c9887703c05032e…` |
| `results/task10c/RUN_NOTES.md` | `results/task10c/RUN_NOTES.public.md` | `3c8997777a409d34…` |

`results/task6/hook_tests.txt`, a test log of local development tooling unrelated to the experiments (SHA-256
`18e0fbebfac22e12…`), was withdrawn from the published tree and kept in the archive.

Earlier commits contain in-place redacted versions of these files, each starting with a disclosure header (§5).

## 5. History sanitization (2026-11-28)

The repository history was rewritten once, before publication, with a deterministic filter applied to every commit.
Authorship, dates and the commit sequence are unchanged, and every commit message carries a publication note.

**What changed:**
- Local development-tool files (configuration, instructions, hook scripts and their test log, and one stored review
  report) were removed from all commits.
- In evidence files, names of local development tools and review roles were replaced by neutral descriptions, and
  lines about local development-tool files were omitted. Each such file starts with a disclosure header giving the
  SHA-256 of its byte-exact original.
- In documentation, the same names were replaced with the neutral wording later adopted in the documents themselves.
- Local user paths (`/home/user`), the user name, the machine name (`host`) and private network addresses
  (`<private-ip>`) in recorded logs and JSON were replaced with placeholders. These files carry no individual header.
- Source code and scientific content are unchanged. The final source fingerprint is `26b09326…`, and numerical
  values, decisions and verdicts are untouched.

**Consequences:**
- 657 entries in the frozen-evidence hash lists of Tasks 3–8.3 (for example `frozen_sha256.txt`) no longer match
  the published files, because the placeholders changed those files. Before the rewrite, 29 entries already did not
  match. The byte-exact originals are in the private evidence archive and match the recorded hashes.
- Evidence records and documents that name a Git commit use the pre-publication commit IDs. They map as follows:

| Pre-publication ID | Published ID | Commit |
|---|---|---|
| `b7e5b41` | `e32784a` | Week 1 simulation baseline |
| `01d9869` | `a7e3715` | Nav2 navigation, actuator watchdog and stability diagnostics |
| `a87e540` | `c004654` | Watchdog configuration hardening |
| `85f1fed` | `cad3fd6` | Nav2 navigation and robustness research checkpoint |
| `0dcb6f0` | `639ddd5` | README build and test section |
| `f81f4fb` | `9550fde` | Reliability-aware safety layer, fault-tolerant navigation and benchmark evidence |

A private backup of the pre-publication history is kept locally. It has not been published.

"""Shared constants and helpers for the Task 12E analysis (read-only over results/task12d/campaign).

Nothing in this package writes into the sealed campaign directory. All outputs go to results/task12e/.
"""
import json
import os
import sys

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))
CAMPAIGN = os.path.join(REPO, 'results', 'task12d', 'campaign')
RUNS = os.path.join(CAMPAIGN, 'runs')
OUT = os.path.join(REPO, 'results', 'task12e')
FROZEN = os.path.join(REPO, 'results', 'task12d_0', 'FROZEN_SOURCE.json')
SRC_PKG = os.path.join(REPO, 'src', 'rar_sim_bringup')
MAP_YAML = os.path.join(SRC_PKG, 'maps', 'tb3_sandbox.yaml')

EXPECTED_SRC = '64daa024d12c17a08b02c351490257b22fd928ee13b169a06a3d104efc65c5b1'
EXPECTED_PLAN = '941a8fcebb70fcdf1da4340d759b21e2888b09cea29058eaa4b2a523690bfd5f'
SEGMENT_BOUNDARY_ORDER = 84          # orders 0-83: 26 Nov 2026; 84-149: 27 Nov 2026 (resume, changed host memory)
BOOT_N, BOOT_SEED = 10000, 12        # preregistered stratified bootstrap

SCEN_ORDER = ['R0', 'R1', 'R2', 'R3', 'R4', 'R5', 'R6', 'K1']
SCEN_LABEL = {
    'R0': 'R0 clean',
    'R1': 'R1 LiDAR drop 3 s',
    'R2': 'R2 odom+TF drop 3 s',
    'R3': 'R3 LiDAR 3x1 s',
    'R4': 'R4 LiDAR permanent',
    'R5': 'R5 /odom drop 3 s (TF kept)',
    'R6': 'R6 /odom yaw bias 6 s',
    'K1': 'K1 supervisor kill (P only)',
}
ARMS = ['baseline', 'proposed']
ARM_SHORT = {'baseline': 'B', 'proposed': 'P'}
MISSIONS = ['M1', 'M2']

# Reference data-viz palette (validated adjacent pair, slots 1-2) and status palette.
COLOR = {'baseline': '#257de0', 'proposed': '#f47230'}
STATUS = {'NORMAL': '#0aac23', 'DEGRADED': '#fbb315', 'RECOVERY_PENDING': '#f18a59', 'STOP_REQUIRED': '#dc3c3d',
          'other': '#9c9c9c'}
TEXT, TEXT2, GRID = '#191919', '#666666', '#e6e6e6'


def import_frozen():
    """Imports the frozen analysis modules from the working tree (identity checked by the audit)."""
    if SRC_PKG not in sys.path:
        sys.path.insert(0, SRC_PKG)
    from rar_sim_bringup import benchmark_core as bc  # noqa: E402
    from rar_sim_bringup import benchmark_campaign as bcamp  # noqa: E402
    from rar_sim_bringup import nav2_checks as nc  # noqa: E402
    from rar_sim_bringup import provenance  # noqa: E402
    return bc, bcamp, nc, provenance


def load_json(path):
    with open(path) as f:
        return json.load(f)


def load_jsonl(path):
    with open(path) as f:
        return [json.loads(x) for x in f if x.strip()]


def dump(path, obj):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, 'w') as f:
        json.dump(obj, f, indent=1, sort_keys=False, default=str)
        f.write('\n')


def load_runs():
    """Per-run records produced by extract.py."""
    return load_jsonl(os.path.join(OUT, 'runs.jsonl'))

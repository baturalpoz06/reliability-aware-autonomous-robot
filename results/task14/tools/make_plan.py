#!/usr/bin/env python3
"""Task 14: frozen 20-run targeted validation/comparison plan (docs/V2_TASK14_PREREGISTRATION.md). Deterministic."""
import argparse
import json
import os
import random
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', '..', '..', 'src', 'rar_sim_bringup'))
from rar_sim_bringup import benchmark_core as bc  # noqa: E402
from rar_sim_bringup import benchmark_campaign as camp  # noqa: E402

CELLS = [  # (scenario, mission, arm, rep)
    # A. matched clean CPU / overhead comparison (V1 vs Task 13 V2 manager vs Task 14 V2 manager)
    ('R0', 'M1', 'proposed', 0), ('R0', 'M2', 'proposed', 0), ('R0', 'M1', 'v2legacy', 0), ('R0', 'M2', 'v2legacy', 0),
    ('R0', 'M1', 'v2', 0), ('R0', 'M2', 'v2', 0),
    # B. intermittent LiDAR: adaptive recovery and abort attribution under the R3 conditions
    ('R3', 'M1', 'v2', 0), ('R3', 'M2', 'v2', 0), ('R3', 'M2', 'v2', 1), ('R3', 'M2', 'v2fixed', 0),
    # C. long /odom hold (TF kept): Nav2 progress failures during a safety hold; error codes and attribution
    ('R8', 'M1', 'v2', 0), ('R8', 'M2', 'v2', 0), ('R8', 'M1', 'v2legacy', 0),
    # D. unrelated planner failure (goal inside a pillar, no fault): no retry by V2; the retry control retries
    ('R0', 'M3', 'v2', 0), ('R0', 'M3', 'retry', 0),
    # E. temporary LiDAR and odometry+TF loss, permanent LiDAR loss, supervisor loss, odometry-topic loss (final source)
    ('R1', 'M1', 'v2', 0), ('R2', 'M1', 'v2', 0), ('R4', 'M1', 'v2', 0), ('K1', 'M1', 'v2', 0), ('R5', 'M1', 'v2', 0),
]
SEED = 14


def build():
    specs = [bc.RunSpec(*c) for c in CELLS]
    random.Random(SEED).shuffle(specs)
    return [dict(x.as_dict(), order=i, block=0, domain_id=100 + i) for i, x in enumerate(specs)]


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--out')
    a = ap.parse_args()
    plan = build()
    doc = {'purpose': 'Task 14 targeted validation and comparison (frozen)', 'sha256': camp.plan_sha(plan),
           'n': len(plan), 'seed': SEED, 'runs': plan, 'reserve_runs': 4,
           'reserve_rule': 'reserve runs only re-attempt runs classified infrastructure_failure/incomplete, same spec '
                           'with rep+10; never to replace a valid run'}
    if a.out:
        open(a.out, 'w').write(json.dumps(doc, indent=1) + '\n')
    print(doc['sha256'], doc['n'], [p['run_id'] for p in plan])

#!/usr/bin/env python3
"""Task 13 Phase G: the frozen 48-run comparative plan (deterministic; prints JSON, writes with --out).

Arms (all through nav2_benchmark.launch.py, identical Nav2 params/BT/map/robot/world/relay/onset rule):
  baseline (A, code B) standard Nav2; proposed (B, code P) V1; v2 (C, code V) V2 fault-aware + adaptive recovery;
  retry (D, code G) V1 + generic retry control (same budget/deadline/cooldown, no fault awareness);
  v2fixed (code F) V2 with the fixed V1 recovery hold (ablation of adaptive recovery).
Cells: (scenario, arm) -> runs per mission. Block r holds every cell with r < its count; seeded shuffle per block.
"""
import argparse
import json
import random
import sys
import os

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', '..', '..', 'src', 'rar_sim_bringup'))
from rar_sim_bringup import benchmark_core as bc  # noqa: E402
from rar_sim_bringup import benchmark_campaign as camp  # noqa: E402

CELLS = {   # (scenario, arm): runs per mission (M1, M2)
    ('R1', 'v2'): 2, ('R1', 'retry'): 2,
    ('R2', 'v2'): 2, ('R2', 'retry'): 2,
    ('R3', 'v2'): 2, ('R3', 'v2fixed'): 2, ('R3', 'proposed'): 1,
    ('R5', 'v2'): 2, ('R5', 'v2fixed'): 2, ('R5', 'proposed'): 1,
    ('R0', 'v2'): 2, ('R0', 'proposed'): 1, ('R0', 'baseline'): 1,
    ('R4', 'v2'): 1, ('R4', 'retry'): 1,
}
MISSIONS = ('M1', 'M2')
SEED = 13
DOMAIN_BASE = 100


def build():
    out = []
    for r in range(max(CELLS.values())):
        block = [bc.RunSpec(s, m, a, r) for (s, a), n in sorted(CELLS.items()) if r < n for m in MISSIONS]
        random.Random(SEED * 1000 + r).shuffle(block)
        out.extend(block)
    return [dict(x.as_dict(), order=i, block=x.rep, domain_id=DOMAIN_BASE + i) for i, x in enumerate(out)]


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--out')
    a = ap.parse_args()
    plan = build()
    doc = {'purpose': 'Task 13 Phase G targeted comparative benchmark (frozen)', 'sha256': camp.plan_sha(plan),
           'n': len(plan), 'cells': {'%s:%s' % k: v for k, v in sorted(CELLS.items())}, 'seed': SEED, 'runs': plan}
    txt = json.dumps(doc, indent=1)
    if a.out:
        open(a.out, 'w').write(txt + '\n')
    print(doc['sha256'], doc['n'])

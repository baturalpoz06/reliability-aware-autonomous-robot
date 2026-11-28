"""Task 12D.0 campaign runner: frozen plan, checkpoints, resume without repeats, halts (fake runner, no ROS)."""

import json
import os
from collections import Counter

import pytest

from rar_sim_bringup import benchmark_campaign as bk
from rar_sim_bringup import benchmark_core as bc


def test_frozen_plan_has_150_runs_in_seeded_replicate_blocks():
    p = bk.build_campaign_plan()
    assert len(p) == 150 and p == bk.build_campaign_plan() and len({x['run_id'] for x in p}) == 150
    cells = Counter((x['scenario'], x['arm']) for x in p)
    assert cells[('R0', 'baseline')] == 20 and cells[('R5', 'proposed')] == 12 and cells[('K1', 'proposed')] == 6
    assert ('K1', 'baseline') not in cells and Counter(x['mission'] for x in p) == {'M1': 75, 'M2': 75}
    blocks = [x['block'] for x in p]
    assert blocks == sorted(blocks)                                  # block r completes before block r + 1 starts
    assert all(100 <= x['domain_id'] < 220 for x in p)
    for i in range(1, len(p)):                                       # sequential runs: no domain reuse nearby
        assert p[i]['domain_id'] != p[i - 1]['domain_id']


def fake_run(cdir, spec, kind='valid', contact=False):
    d = os.path.join(cdir, 'runs', spec['run_id'])
    os.makedirs(d)
    if kind == 'missing':
        return 124
    ev = {'valid': 'complete', 'incomplete': 'incomplete', 'infra': 'infrastructure_failure'}[kind]
    bc.dump_json(os.path.join(d, 'result.json'), {'evidence_status': ev, 'cleanup': {'ok': True}, 'failures': []})
    bc.dump_json(os.path.join(d, 'analysis.json'), {'graph_ok': kind != 'infra', 'status': 4, 'masking_ok': True,
                                                    'clearance': {'contact': contact, 'min_clearance_m': 0.2},
                                                    'stops': {'false_stop_count': 0}})
    bc.write_manifest(d)
    return 0


def make_runner(cdir, kinds=None, log=None):
    kinds = kinds or {}

    def runner(spec, runs_dir, stop_flag=None):
        if log is not None:
            log.append(spec['run_id'])
        k = kinds.get(spec['order'], 'valid')
        return fake_run(cdir, spec, kind=k[0] if isinstance(k, tuple) else k, contact=k == ('valid', 'contact'))
    return runner


PLAN = bk.build_campaign_plan()[:20]


def test_campaign_runs_checkpoints_and_finishes(tmp_path):
    c = str(tmp_path)
    st = bk.run_campaign(c, runner=make_runner(c), conflicts=lambda: [], plan=PLAN)
    assert st['phase'] == 'finished' and st['counts'] == {'valid': 20}
    rows = bk._read_rows(os.path.join(c, 'checkpoint.jsonl'))
    assert [r['run_id'] for r in rows] == [x['run_id'] for x in PLAN]


def test_resume_never_repeats_completed_or_attempted_runs(tmp_path):
    c = str(tmp_path)
    log = []
    st = bk.run_campaign(c, runner=make_runner(c, log=log), conflicts=lambda: [], plan=PLAN, max_runs=7)
    assert st['phase'] == 'halted' and st['completed'] == 7
    os.makedirs(os.path.join(c, 'runs', PLAN[7]['run_id']))          # crashed mid-run: dir exists, no checkpoint
    st = bk.run_campaign(c, runner=make_runner(c, log=log), conflicts=lambda: [], plan=PLAN)
    assert st['phase'] == 'halted' and 'missing evidence' in st['reason']    # the attempted run is not re-run
    assert len(log) == 7 and log == [x['run_id'] for x in PLAN[:7]] and len(set(log)) == len(log)


def test_resume_refuses_a_changed_plan(tmp_path):
    c = str(tmp_path)
    bk.run_campaign(c, runner=make_runner(c), conflicts=lambda: [], plan=PLAN, max_runs=1)
    with pytest.raises(SystemExit):
        bk.run_campaign(c, runner=make_runner(c), conflicts=lambda: [], plan=PLAN[::-1])


@pytest.mark.parametrize('kinds,reason', [
    ({3: 'missing'}, 'missing evidence'),
    ({2: ('valid', 'contact')}, 'safety'),
    ({4: 'infra', 5: 'incomplete', 6: 'infra'}, 'consecutive invalid'),
    ({1: 'infra', 9: 'incomplete'}, 'invalid-run threshold'),        # 2 of 10 > 10 %
])
def test_halt_conditions(tmp_path, kinds, reason):
    c = str(tmp_path)
    st = bk.run_campaign(c, runner=make_runner(c, kinds), conflicts=lambda: [], plan=PLAN)
    assert st['phase'] == 'halted' and reason in st['reason']


def test_one_invalid_in_ten_does_not_halt_and_is_not_excluded(tmp_path):
    c = str(tmp_path)
    st = bk.run_campaign(c, runner=make_runner(c, {4: 'infra'}), conflicts=lambda: [], plan=PLAN[:10])
    assert st['phase'] == 'finished' and st['counts'] == {'valid': 9, 'infrastructure_failure': 1}


def test_stop_file_and_conflicting_processes_halt_before_starting(tmp_path, monkeypatch):
    monkeypatch.setattr(bk, 'CONFLICT_WAIT_S', 0.2)
    c = str(tmp_path)
    open(os.path.join(c, 'STOP'), 'w').close()
    log = []
    st = bk.run_campaign(c, runner=make_runner(c, log=log), conflicts=lambda: [], plan=PLAN)
    assert 'stopped by operator' in st['reason'] and log == []
    c2 = str(tmp_path / 'b')
    st = bk.run_campaign(c2, runner=make_runner(c2, log=log), conflicts=lambda: [(1, 'gz sim')], plan=PLAN,
                         sleep=lambda s: None)
    assert 'conflicting processes' in st['reason'] and log == []


def test_navigation_failures_are_valid_results(tmp_path):
    c = str(tmp_path)
    d = os.path.join(c, 'r')
    os.makedirs(d)
    bc.dump_json(os.path.join(d, 'result.json'), {'evidence_status': 'complete', 'cleanup': {'ok': False}})
    bc.dump_json(os.path.join(d, 'analysis.json'), {'graph_ok': True, 'status': 6, 'success': False,
                                                    'masking_ok': True, 'clearance': {'contact': False}})
    bc.write_manifest(d)
    cls, info = bk.classify(d, 1)
    assert cls == 'valid' and info['status'] == 6 and info['cleanup_ok'] is False
    open(os.path.join(d, 'extra'), 'w').write('x')
    assert bk.classify(d, 1)[0] == 'missing_evidence'               # tampered/unsealed evidence halts

"""Task 12B benchmark core (benchmark_core.py, stream_faults.py): deterministic, no ROS."""

import math
import os

import pytest

from rar_sim_bringup import benchmark_core as bc
from rar_sim_bringup import stream_faults as sf


# ----------------------------------------------------------------------------- stream fault decisions
@pytest.mark.parametrize('group,text,expect', [
    ('lidar', None, ('pass', None, True)), ('lidar', 'drop', ('drop', None, True)),
    ('lidar', '', ('drop', None, True)), ('lidar', 'freeze', ('freeze', None, True)),
    ('odom', 'drop_topic', ('drop_topic', None, True)), ('odom', 'bias=0.10', ('bias', 0.10, True)),
    ('lidar', 'bias=0.1', ('drop', None, False)), ('odom', 'bias=nan', ('drop', None, False)),
    ('odom', 'garbage', ('drop', None, False)), ('odom', 'freeze', ('drop', None, False)),
])
def test_parse_mode_is_conservative(group, text, expect):
    assert sf.parse_mode(group, text) == expect


def test_odometry_source_loss_drops_topic_and_tf_but_topic_loss_keeps_tf():
    assert sf.action('odom', 'drop') == ('drop', None) and sf.action('tf', 'drop') == ('drop', None)
    assert sf.action('odom', 'drop_topic') == ('drop', None) and sf.action('tf', 'drop_topic') == ('pass', None)
    assert sf.action('odom', 'bias', 0.1) == ('bias', 0.1) and sf.action('tf', 'bias', 0.1) == ('pass', None)
    assert sf.action('scan', 'freeze') == ('freeze', None)
    assert sf.GROUP_OF == {'scan': 'lidar', 'odom': 'odom', 'tf': 'odom'}


def test_schedule_validation_and_gate_sequence():
    w = bc.SCENARIOS['R3']['windows']
    assert sf.validate_schedule('lidar', w)
    seq = [sf.gate_at(w, t) for t in (-0.1, 0.0, 0.99, 1.0, 4.99, 5.0, 6.0, 10.5, 11.0, 30.0)]
    assert seq == [None, 'drop', 'drop', None, None, 'drop', None, 'drop', None, None]
    assert sf.gate_at([(0.0, None, 'drop')], 1e6) == 'drop'
    for bad in ([(0.0, 3.0, 'drop'), (2.0, 4.0, 'drop')], [(0.0, None, 'drop'), (5.0, 6.0, 'drop')],
                [(0.0, 3.0, 'nonsense')], [(1.0, 1.0, 'drop')]):
        with pytest.raises(ValueError):
            sf.validate_schedule('lidar', bad)


# ----------------------------------------------------------------------------- scenarios, plan, identity
def test_scenarios_validate_and_component_loss_is_single_arm():
    assert bc.validate_scenarios()
    assert bc.arms_for('K1') == ('proposed',) and bc.arms_for('R1') == bc.ARMS
    with pytest.raises(ValueError):
        bc.RunSpec('K1', 'M1', 'baseline', 0)
    assert {s['category'] for s in bc.SCENARIOS.values()} == {'clean', 'real', 'diagnostic', 'component'}


def test_plan_is_seeded_blocked_and_has_unique_domains():
    cells = [('R0', 'M1'), ('R1', 'M1'), ('K1', 'M1')]
    a, b = bc.build_plan(cells, 2), bc.build_plan(cells, 2)
    assert a == b and len(a) == 2 * 5
    for rep in (0, 1):
        block = [(x['scenario'], x['arm']) for x in a if x['rep'] == rep]
        assert sorted(block) == sorted([('R0', 'baseline'), ('R0', 'proposed'), ('R1', 'baseline'),
                                        ('R1', 'proposed'), ('K1', 'proposed')])
    assert len({x['domain_id'] for x in a}) == len(a) and len({x['run_id'] for x in a}) == len(a)
    assert a[0]['run_id'].endswith('_r00') and bc.RunSpec('R1', 'M2', 'proposed', 3).run_id == 'R1_M2_P_r03'


def test_run_dir_is_never_reused(tmp_path):
    d = bc.make_run_dir(str(tmp_path), 'R1_M1_B_r00')
    assert os.path.isdir(d)
    with pytest.raises(FileExistsError):
        bc.make_run_dir(str(tmp_path), 'R1_M1_B_r00')


# ----------------------------------------------------------------------------- onset trigger
def gt_line(v, t0=0.0, t1=20.0, dt=0.01, stop_at=None, x0=0.0):
    out, x = [], x0
    t = t0
    while t <= t1 + 1e-9:
        out.append((round(t, 4), x, 0.0, 0.0))
        if stop_at is None or t < stop_at:
            x += v * dt
        t += dt
    return out


def test_onset_trigger_needs_progress_and_sustained_speed():
    trig = bc.OnsetTrigger(0.0)
    onset = None
    for t, x, y, _ in gt_line(0.13):
        onset = trig.feed(t, x, y) or onset
    assert onset == pytest.approx(0.80 / 0.13, abs=0.02)
    slow = bc.OnsetTrigger(0.0, timeout_s=10.0)
    for t, x, y, _ in gt_line(0.04, t1=40.0):
        slow.feed(t, x, y)
    assert slow.onset is None and slow.expired


def test_onset_trigger_ignores_samples_before_goal_and_duplicates():
    trig = bc.OnsetTrigger(5.0)
    for t, x, y, _ in gt_line(0.13, t1=30.0):
        trig.feed(t, x, y)
        trig.feed(t, x, y)                      # duplicate GT rows do not change progress or speed
    assert trig.onset == pytest.approx(5.0 + 0.80 / 0.13, abs=0.02)


def test_fault_events_and_permanent_cancel_rule():
    ev = bc.fault_events('R3', 10.0, 60.0)
    assert [(e.onset, e.cleared, e.severity) for e in ev] == [(10.0, 11.0, 'stop'), (15.0, 16.0, 'stop'),
                                                             (20.0, 21.0, 'stop')]
    assert bc.fault_events('R4', 10.0, 60.0)[0].cleared is None
    assert bc.cancel_time('R4', 10.0) == 25.0 and bc.cancel_time('R1', 10.0) is None
    assert bc.cancel_time('K1', 10.0) == 25.0 and bc.fault_events('R0', None, 60.0) == []


# ----------------------------------------------------------------------------- graph gate (masking by healthy publishers)
def healthy_graph(arm):
    pubs = {'/scan': ['rar_stream_relay'], '/odom': ['rar_stream_relay'],
            '/tf': ['amcl', 'rar_stream_relay', 'robot_state_publisher'], '/rar_raw/scan': ['ros_gz_bridge'],
            '/rar_raw/odom': ['ros_gz_bridge'], '/rar_raw/tf': ['ros_gz_bridge'], '/cmd_vel': ['collision_monitor'],
            '/cmd_vel_smoothed': ['velocity_smoother']}
    subs = {'/cmd_vel_smoothed': ['collision_monitor']}
    if arm == 'proposed':
        pubs['/cmd_vel_limited'] = ['rar_velocity_limiter']
        subs = {'/cmd_vel_smoothed': ['rar_velocity_limiter'], '/cmd_vel_limited': ['collision_monitor']}
    return pubs, subs


@pytest.mark.parametrize('arm', bc.ARMS)
def test_graph_gate_passes_for_the_benchmark_graph(arm):
    assert all(bc.graph_checks(arm, *healthy_graph(arm)).values())


@pytest.mark.parametrize('topic,extra,check', [
    ('/scan', 'ros_gz_bridge', 'scan_sole_relay'),           # remap missing: healthy bridge masks the fault
    ('/odom', 'ros_gz_bridge', 'odom_sole_relay'),
    ('/tf', 'ros_gz_bridge', 'tf_no_bridge'),                # odom->base_footprint would bypass the relay
    ('/tf', 'some_node', 'tf_publishers_known'),
    ('/cmd_vel', 'rar_move', 'cmd_vel_sole_cm'),
])
def test_graph_gate_detects_duplicate_publishers(topic, extra, check):
    pubs, subs = healthy_graph('baseline')
    pubs[topic] = pubs[topic] + [extra]
    c = bc.graph_checks('baseline', pubs, subs)
    assert c[check] is False


def test_graph_gate_detects_wrong_arm_wiring():
    pubs, subs = healthy_graph('baseline')
    assert bc.graph_checks('proposed', pubs, subs)['limited_sole_limiter'] is False
    pubs, subs = healthy_graph('proposed')
    assert bc.graph_checks('baseline', pubs, subs)['no_limiter'] is False


# ----------------------------------------------------------------------------- metrics
def test_fault_exposed_travel_continuing_versus_stopping():
    base = bc.fault_metrics(gt_line(0.13), 10.0, 13.0, 20.0)
    assert base['fault_exposed_travel_m'] == pytest.approx(0.39, abs=0.005)
    assert base['rest_onset'] is None and base['stopping_time_s'] is None and not base['stopped_before_clear']
    prop = bc.fault_metrics(gt_line(0.13, stop_at=10.6), 10.0, 13.0, 20.0)
    assert prop['fault_exposed_travel_m'] == pytest.approx(0.078, abs=0.005)
    assert prop['stopping_time_s'] == pytest.approx(0.6, abs=0.02)
    assert prop['stopping_distance_m'] == pytest.approx(0.078, abs=0.005)
    assert prop['recovery_censored'] is True                   # never moved again before the run end


def test_motion_recovery_after_clearance():
    gt = [g for g in gt_line(0.13, t1=10.6)]
    x = gt[-1][1]
    gt += [(round(10.6 + i * 0.01, 4), x, 0.0, 0.0) for i in range(1, 400)]          # rest until 14.6
    x2 = x
    for i in range(1, 300):
        x2 += 0.13 * 0.01
        gt.append((round(14.6 + i * 0.01, 4), x2, 0.0, 0.0))
    m = bc.fault_metrics(gt, 10.0, 13.0, 17.5)
    assert m['motion_recovery_s'] == pytest.approx(1.61, abs=0.02) and m['recovery_censored'] is False


def test_masking_counts_messages_inside_drop_windows():
    assert bc.masking([9.9, 10.05, 13.2], [(10.0, 13.0)], 'scan')['ok']
    leak = bc.masking([9.9, 11.0, 12.0, 13.2], [(10.0, 13.0)], 'scan')
    assert leak['in_window'] == 2 and not leak['ok']
    assert bc.masking([50.0], [(10.0, None)], 'scan')['in_window'] == 1


def test_clearance_flags_contact():
    far = bc.clearance([(0.0, -2.0, -0.5, 0.0)])
    assert far['evaluable'] and far['min_clearance_m'] > 0.5 and not far['contact']
    hit = bc.clearance([(0.0, -1.1, 0.2, 0.0)])               # robot centre 0.2 m from pillar (-1.1, 0) centre
    assert hit['contact'] and hit['near_contact']
    assert bc.clearance([]) == {'evaluable': False}


# ----------------------------------------------------------------------------- evidence integrity
def test_manifest_detects_changed_missing_and_unlisted(tmp_path):
    d = str(tmp_path)
    for n in ('result.json', 'series.json'):
        open(os.path.join(d, n), 'w').write('{}')
    assert bc.write_manifest(d) == 2 and bc.verify_manifest(d) == (True, [])
    open(os.path.join(d, 'series.json'), 'w').write('{"x": 1}')
    open(os.path.join(d, 'extra.json'), 'w').write('{}')
    os.remove(os.path.join(d, 'result.json'))
    ok, probs = bc.verify_manifest(d)
    assert not ok and sorted(probs) == ['changed series.json', 'missing result.json', 'unlisted extra.json']
    assert bc.verify_manifest(str(tmp_path / 'nothing'))[0] is False


# ----------------------------------------------------------------------------- end-to-end analysis of synthetic runs
def synthetic(arm, sid='R1', stop_proposed=True, accepted=True, failures=()):
    """Mission from sim 0 to 30 s at RTF 1 (wall = sim + 1000); fault onset 10 s; proposed stops at 10.6 s."""
    stop = 10.6 if (arm == 'proposed' and stop_proposed) else None
    resume = 15.5 if stop else None
    gt, x, t = [], -2.0, 0.0
    while t <= 30.0 + 1e-9:
        gt.append([round(t, 3), x, -0.5, 0.0])
        if stop is None or t < stop or (resume and t >= resume):
            x += 0.13 * 0.01
        t += 0.01
    clock = [[1000.0 + i * 0.05, i * 0.05] for i in range(0, 640)]
    tw = {k: [] for k in ('nav', 'smoothed', 'limited', 'cmd_vel')}
    for i in range(0, 600):
        s = i * 0.05
        w = 1000.0 + s
        zero = stop is not None and 10.5 <= s < 15.4
        tw['smoothed'].append([w, s, 0.13, 0.0])
        tw['cmd_vel'].append([w + 0.002, s, 0.0 if zero else 0.13, 0.0])
        if arm == 'proposed':
            tw['limited'].append([w + 0.001, s, 0.0 if zero else 0.13, 0.0])
    win = [(10.0 + a, None if b is None else 10.0 + b) for a, b, _ in bc.SCENARIOS[sid]['windows']]
    rx_scan = [[i * 0.2, 1000.0 + i * 0.2] for i in range(150)
               if not any(a <= i * 0.2 < (b if b is not None else 1e9) for a, b in win)]
    series = {'gt': gt, 'clock': clock, 'twist': tw, 'rx': {'scan': rx_scan, 'odom': [], 'tf_odom_base': []},
              'decision': [[1010.45, 10.45, 'STOP_REQUIRED', 'rar_supervisor: decision', 2, {}]] if arm == 'proposed'
              else [], 'cm_state': [], 'wd_status': [[1.0, 'timeouts=0'], [29.0, 'timeouts=0']]}
    grp = bc.SCENARIOS[sid]['group']
    edges = []
    for a, b in win:                                 # relay-confirmed edges (host monotonic = wall here)
        edges.append({'mono': 1000.0 + a, 'group': grp, 'mode': 'drop', 'value': None, 'valid': True})
        if b is not None:
            edges.append({'mono': 1000.0 + b, 'group': grp, 'mode': 'pass', 'value': None, 'valid': True})
    result = {'relay_counts': {'stream_relay_counts.json': {'edges': edges}},
              'spec': bc.RunSpec(sid, 'M1', arm, 0).as_dict(), 'failures': list(failures),
              'graph_checks': {'ok': True}, 'onset_sim': 10.0, 'onset_wall': 1010.0,
              'goal': {'accepted': accepted, 'accepted_sim': 0.0, 'accepted_wall': 1000.0, 'result_sim': 30.0,
                       'result_wall': 1030.0, 'status': 4}}
    return result, series


def test_analysis_both_arms_same_fault_exposure_definitions():
    b = bc.analyze(*synthetic('baseline'))
    p = bc.analyze(*synthetic('proposed'))
    assert b['valid'] and p['valid'] and b['success'] and p['success']
    assert b['fault']['fault_exposed_travel_m'] == pytest.approx(0.39, abs=0.01)
    assert p['fault']['fault_exposed_travel_m'] < 0.1 and p['fault']['stopping_time_s'] == pytest.approx(0.6, abs=0.05)
    assert p['detection_latency_wall_s'] == pytest.approx(0.45) and p['detected_state'] == 'STOP_REQUIRED'
    assert 'detection_latency_wall_s' not in b
    assert b['masking_ok'] and p['masking_ok']
    assert p['stops']['intended_stop_count'] == 1 and p['stops']['false_stop_count'] == 0
    assert b['stops']['false_stop_structural_zero'] and b['stops']['healthy_halts_per_min'] == 0.0
    assert p['rtf'] == pytest.approx(1.0, abs=0.01)


def test_analysis_permanent_fault_window_covers_the_rest_of_the_run():
    p = bc.analyze(*synthetic('proposed', sid='R4'))
    assert p['stops']['windows'][0][1] == pytest.approx(1030.0)
    assert p['stops']['false_stop_count'] == 0


def test_analysis_flags_masking_leak_and_failed_runs():
    res, ser = synthetic('baseline')
    ser['rx']['scan'] = [[s, 1000 + s] for s in (10.5, 11.0)]
    assert bc.analyze(res, ser)['masking_ok'] is False
    res, ser = synthetic('baseline', accepted=False)
    a = bc.analyze(res, ser)
    assert a['evaluable'] is False and a['reason'] == 'goal not accepted'
    res, ser = synthetic('proposed', failures=['RuntimeError: graph gate failed'])
    assert bc.analyze(res, ser)['valid'] is False


def test_analysis_without_onset_is_a_pre_fault_failure():
    res, ser = synthetic('baseline')
    res['onset_sim'] = res['onset_wall'] = None
    a = bc.analyze(res, ser)
    assert a['pre_fault_failure'] and 'fault' not in a


def test_sim_to_wall_interpolation():
    clock = [(100.0, 0.0), (101.0, 0.9)]
    assert bc.sim_to_wall(clock, 0.45) == pytest.approx(100.5)
    assert bc.sim_to_wall(clock, 2.0) is None and math.isclose(bc.sim_to_wall(clock, 0.0), 100.0)


def test_gate_files_match_relay_names_and_cleanup_clears_every_gate(tmp_path):
    from rar_sim_bringup import benchmark_harness as bh
    d = str(tmp_path)
    for g in sf.GROUPS:                                          # stream_relay reads <gate_dir>/gate_<group>
        assert bh.GATE_FILE[g] == 'gate_%s' % g
    assert bh.GATE_FILE['isolated_imu'] == 'gate_isolated_imu'   # nav2_benchmark.launch.py fault_relay gate
    bh.set_gate(d, 'lidar', 'drop')
    bh.set_gate(d, 'odom', 'bias=0.10')
    assert open(os.path.join(d, 'gate_odom')).read() == 'bias=0.10'
    assert sorted(os.listdir(d)) == ['gate_lidar', 'gate_odom']           # no .tmp left behind
    for g in bh.GATE_FILE:
        bh.set_gate(d, g, None)
    assert os.listdir(d) == []

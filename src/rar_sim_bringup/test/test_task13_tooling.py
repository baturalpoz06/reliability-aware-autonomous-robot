"""Task 13: benchmark tooling corrections (Phase D) and V2 arm plumbing; no ROS graph, no Gazebo."""

import importlib.util
import json
import os

import pytest

from rar_sim_bringup import benchmark_campaign as camp
from rar_sim_bringup import benchmark_core as bc
from rar_sim_bringup import benchmark_scoring as bs

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))
SEALED = os.path.join(REPO, 'results', 'task12d', 'campaign', 'runs')


# ---- fix 1: receptions before the first /clock -------------------------------------------------------------------
def test_masking_ignores_pre_clock_receptions():
    m = bc.masking([None, None, 1.0, 5.5], [(5.0, 6.0)], 'scan')
    assert m == {'stream': 'scan', 'in_window': 1, 'ok': False}
    assert bc.masking([None, 1.0], [(5.0, None)], 'scan')['ok']


# ---- fix 2: classification -----------------------------------------------------------------------------------------
def _run_dir(tmp_path, graph_checks, analysis=None, evidence='complete', error=None):
    d = tmp_path / 'r'
    d.mkdir()
    res = {'evidence_status': evidence, 'graph_checks': graph_checks, 'cleanup': {'ok': True}, 'failures': []}
    if error:
        res['analysis_error'] = error
    (d / 'result.json').write_text(json.dumps(res))
    if analysis is not None:
        (d / 'analysis.json').write_text(json.dumps(analysis))
    bc.write_manifest(str(d))
    return str(d)


def test_missing_analysis_is_incomplete_not_infrastructure(tmp_path):
    d = _run_dir(tmp_path, {'a': True, 'b': True}, error="TypeError: '<=' not supported")
    cls, info = camp.classify(d, 0)
    assert cls == 'incomplete' and info['graph_ok'] and 'analysis_error' in info['reason']


def test_graph_gate_read_from_result(tmp_path):
    d = _run_dir(tmp_path, {'a': True, 'b': False}, analysis={'graph_ok': True, 'masking_ok': True})
    assert camp.classify(d, 0)[0] == 'infrastructure_failure'


def test_valid_classification_unchanged(tmp_path):
    d = _run_dir(tmp_path, {'a': True}, analysis={'graph_ok': True, 'masking_ok': True})
    assert camp.classify(d, 0)[0] == 'valid'


def test_masking_failure_still_incomplete(tmp_path):
    d = _run_dir(tmp_path, {'a': True}, analysis={'graph_ok': True, 'masking_ok': False})
    assert camp.classify(d, 0)[0] == 'incomplete'


# ---- fix 3: CM halts inside fault windows ---------------------------------------------------------------------------
def _cm_record():
    t = [10.0 + 0.05 * i for i in range(200)]
    demand = [(x, 0.1, 0.0) for x in t]
    output = [(x, 0.0 if 12.0 <= x < 13.0 else 0.1, 0.0) for x in t]
    return bs.RunRecord('baseline', t[0], t[-1], demand=demand, output=output, limited=None,
                        faults=[bs.FaultEvent('lidar', 'stop', 11.5, 14.5)], cm_active=[(12.0, 13.0)])


def test_cm_halt_default_is_historical_cm_stop():
    s = bs.score(_cm_record()).summary()
    assert s['cm_stop_count'] == 1 and s['intended_stop_count'] == 0


def test_cm_halt_window_aware_is_intended():
    s = bs.score(_cm_record(), {'cm_window_aware': True}).summary()
    assert s['cm_stop_count'] == 0 and s['intended_stop_count'] == 1
    assert s['healthy_halts_per_min'] == 0.0


def test_cm_halt_outside_window_still_cm_stop_when_window_aware():
    r = _cm_record()
    r.faults = [bs.FaultEvent('lidar', 'stop', 20.0, 21.0)]
    s = bs.score(r, {'cm_window_aware': True}).summary()
    assert s['cm_stop_count'] == 1


# ---- fix 4 + reproducibility of the sealed V1 analysis ---------------------------------------------------------------
@pytest.mark.skipif(not os.path.isdir(os.path.join(SEALED, 'R1_M1_P_r03')), reason='sealed Task 12D evidence absent')
def test_v1_rules_reproduce_sealed_analysis_and_v2_uses_confirmed_edge():
    from rar_sim_bringup import nav2_checks as nc
    d = os.path.join(SEALED, 'R1_M1_P_r03')
    res, series = json.load(open(os.path.join(d, 'result.json'))), json.load(open(os.path.join(d, 'series.json')))
    sealed = json.load(open(os.path.join(d, 'analysis.json')))
    occ = nc.OccupancyMap(os.path.join(REPO, 'src', 'rar_sim_bringup', 'maps', 'tb3_sandbox.yaml')).occupied_points()
    v1 = bc.analyze(res, series, occ)
    assert v1['detection_latency_wall_s'] == pytest.approx(sealed['detection_latency_wall_s'], abs=1e-9)
    assert v1['stops'] == sealed['stops']
    v2 = bc.analyze(res, series, occ, rules='v2')
    assert v2['detection_onset'] == 'confirmed_relay_edge'
    edge = min(e['mono'] for e in res['relay_counts']['stream_relay_counts.json']['edges'] if e['mode'] != 'pass')
    assert edge > res['onset_wall']
    assert v2['detection_latency_wall_s'] == pytest.approx(
        sealed['detection_latency_wall_s'] - (edge - res['onset_wall']), abs=1e-9)
    with pytest.raises(ValueError):
        bc.analyze(res, series, occ, rules='v3')


@pytest.mark.skipif(not os.path.isdir(os.path.join(SEALED, 'R3_M1_P_r02')), reason='sealed Task 12D evidence absent')
def test_previously_crashing_run_now_analyzes():
    d = os.path.join(SEALED, 'R3_M1_P_r02')
    res, series = json.load(open(os.path.join(d, 'result.json'))), json.load(open(os.path.join(d, 'series.json')))
    a = bc.analyze(res, series, None)
    assert a['masking_ok'] is True and a['success'] is True


# ---- fix 5: conflict guard -------------------------------------------------------------------------------------------
@pytest.mark.parametrize('argv,expected', [
    (['/usr/bin/python3', '/home/u/ws/install/rar_sim_bringup/lib/rar_sim_bringup/rar_benchmark', 'run'], True),
    (['/usr/bin/python3', '/opt/ros/jazzy/bin/ros2', 'run', 'rar_sim_bringup', 'rar_benchmark', 'run'], True),
    (['timeout', '600', 'ros2', 'run', 'rar_sim_bringup', 'rar_benchmark', 'run'], True),
    (['/usr/bin/python3', '-m', 'rar_sim_bringup.benchmark_harness', 'run'], True),
    (['/usr/bin/python3', '/x/lib/rar_sim_bringup/rar_mission_manager', '--ros-args'], True),
    (['/usr/bin/python3', '/x/lib/rar_sim_bringup/rar_benchmark_campaign', 'start'], False),
    (['/usr/bin/python3', '/opt/ros/jazzy/bin/ros2', 'run', 'rar_sim_bringup', 'rar_benchmark_campaign'], False),
    (['bash', '-c', 'rar_benchmark run'], False),
    (['vim', 'rar_benchmark'], False),
    (['grep', 'rar_benchmark'], False),
])
def test_conflict_guard_recognises_harness(argv, expected):
    assert bc._is_benchmark_process(argv) is expected


def test_harness_excludes_its_own_ancestors():
    parents = {50: 40, 40: 30, 30: 1, 1: 0}
    assert bc.ancestor_pids(50, parents.get) == [50, 40, 30, 1]
    procs = {50: 'python3 /x/rar_benchmark run', 40: 'python3 /opt/ros/jazzy/bin/ros2 run rar_sim_bringup '
             'rar_benchmark run', 77: 'python3 /x/rar_benchmark run'}
    assert [p for p, _ in bc.conflicting_processes(procs, own_pids=[50, 40, 30, 1])] == [77]
    assert os.getpid() in bc.ancestor_pids()


# ---- V2 plumbing -------------------------------------------------------------------------------------------------
def test_v1_plan_hash_unchanged():
    assert camp.plan_sha(camp.build_campaign_plan()) == \
        '941a8fcebb70fcdf1da4340d759b21e2888b09cea29058eaa4b2a523690bfd5f'


def test_run_ids_unique_per_arm():
    ids = {bc.RunSpec('R1', 'M1', a, 0).run_id for a in bc.ALL_ARMS}
    assert ids == {'R1_M1_B_r00', 'R1_M1_P_r00', 'R1_M1_V_r00', 'R1_M1_F_r00', 'R1_M1_G_r00', 'R1_M1_L_r00'}
    assert bc.RunSpec('K1', 'M1', 'v2', 0).run_id == 'K1_M1_V_r00'
    with pytest.raises(ValueError):
        bc.RunSpec('K1', 'M1', 'baseline', 0)
    assert bc.ARMS == ('baseline', 'proposed')


def _pubs(arm, mgr_cmd=False):
    p = {'/scan': ['rar_stream_relay'], '/odom': ['rar_stream_relay'], '/rar_raw/scan': ['ros_gz_bridge'],
         '/rar_raw/odom': ['ros_gz_bridge'], '/rar_raw/tf': ['ros_gz_bridge'],
         '/tf': ['amcl', 'rar_stream_relay', 'robot_state_publisher'], '/cmd_vel': ['collision_monitor'],
         '/cmd_vel_smoothed': ['velocity_smoother'], '/cmd_vel_limited': ['rar_velocity_limiter'],
         '/cmd_vel_nav': ['controller_server'], '/rar_mission/status': ['rar_mission_manager']}
    if mgr_cmd:
        p['/cmd_vel_nav'] = ['controller_server', 'rar_mission_manager']
    s = {'/cmd_vel_limited': ['collision_monitor'], '/cmd_vel_smoothed': ['rar_velocity_limiter'],
         '/rar_mission/goal': ['rar_mission_manager']}
    return p, s


@pytest.mark.parametrize('arm', bc.MISSION_ARMS)
def test_graph_checks_mission_arms(arm):
    p, s = _pubs(arm)
    c = bc.graph_checks(arm, p, s)
    assert all(c.values()) and c['mission_manager_no_cmd']
    p, s = _pubs(arm, mgr_cmd=True)
    assert not bc.graph_checks(arm, p, s)['mission_manager_no_cmd']


def test_graph_checks_v1_arm_rejects_stray_mission_manager():
    p, s = _pubs('proposed')
    assert not bc.graph_checks('proposed', p, s)['no_mission_manager']
    p['/rar_mission/status'] = []
    assert all(bc.graph_checks('proposed', p, s).values())


def test_benchmark_launch_arm_table():
    path = os.path.join(REPO, 'src', 'rar_sim_bringup', 'launch', 'nav2_benchmark.launch.py')
    spec = importlib.util.spec_from_file_location('nav2_benchmark_launch', path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    assert set(mod.ARMS) == set(bc.ALL_ARMS)
    assert set(mod.V2_ARGS) == set(bc.V2_ARMS)
    assert mod.V2_ARGS['v2']['supervisor_recovery_policy'] == 'adaptive'
    assert mod.V2_ARGS['v2fixed']['supervisor_recovery_policy'] == 'fixed'
    assert mod.V2_ARGS['retry']['mission_policy'] == 'generic'
    assert mod.V2_ARGS['v2']['mission_policy'] == mod.V2_ARGS['v2fixed']['mission_policy'] == 'fault_aware'


def test_task14_legacy_arm_reproduces_task13_manager_and_new_scenarios():
    path = os.path.join(REPO, 'src', 'rar_sim_bringup', 'launch', 'nav2_benchmark.launch.py')
    spec = importlib.util.spec_from_file_location('nav2_benchmark_launch14', path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    leg = mod.V2_ARGS['v2legacy']
    assert leg['mission_attribution'] == 'window' and leg['mission_clock_mode'] == 'subscription'
    assert 'mission_attribution' not in mod.V2_ARGS['v2'] and 'mission_clock_mode' not in mod.V2_ARGS['v2']
    assert bc.SCENARIOS['R8']['windows'] == [(0.0, 15.0, 'drop_topic')]
    assert bc.MISSIONS['M3'] == 'occupied_goal'
    from rar_sim_bringup import nav2_checks as nc
    assert 'occupied_goal' not in nc.SCENARIOS
    gx, gy, _ = bc.mission_def('occupied_goal')['goal']
    assert bc.mission_def('occupied_goal')['start'] == nc.SCENARIOS['heldout']['start']
    assert min(((gx - px) ** 2 + (gy - py) ** 2) ** 0.5 for px, py in nc.PILLARS) < nc.PILLAR_RADIUS
    assert camp.plan_sha(camp.build_campaign_plan()) == \
        '941a8fcebb70fcdf1da4340d759b21e2888b09cea29058eaa4b2a523690bfd5f'

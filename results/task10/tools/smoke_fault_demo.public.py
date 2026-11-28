# Publication-safe copy of results/task10/tools/smoke_fault_demo.py (prepared for publication, 2026-11-28). Names of local development tools and review roles were replaced by neutral descriptions, local paths were shortened and lines about local development-tool files were omitted; scientific content, data and decisions are unchanged. Original SHA-256 0c9887703c05032e07d61bde4e3e124841112087ec8bec6aab8557184a52d74d, kept in the local evidence archive.
"""Task 10A simulation smoke test (evidence tool, outside src/): live sensors + deterministic faults on isolated topics.

Starts sim_headless (no Nav2) and sensor_health_demo.launch.py with the project's SimSession in a fresh domain, records
every /diagnostics message (stamped with the monitors' simulation clock), checks which topics the new nodes publish,
then stops both launches with the unchanged harness. Writes results/task10/smoke/<run_id>.json plus the launch logs.

  python3 results/task10/tools/smoke_fault_demo.py --run-id t10s_01 --domain 221
"""

import argparse
import glob
import json
import os
import sys
import tempfile
import time

OUT = os.path.join(os.path.dirname(__file__), '..', 'smoke')
END_SIM_S = 48.0
WINDOWS = {   # must match the defaults in sensor_health_demo.launch.py
    'lidar': [('drop', 20.0, 23.0), ('corrupt', 34.0, 36.0)],
    'imu': [('drop', 26.0, 27.0), ('corrupt', 38.0, 39.0)],
    'odom': [('drop', 30.0, 31.5), ('corrupt', 41.0, 42.0)],
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--run-id')
    ap.add_argument('--domain', type=int)
    ap.add_argument('--reanalyse', metavar='RUN_JSON',
                    help='re-run analyse() on the records of a stored run; writes <run>_reanalysis.json (original kept)')
    a = ap.parse_args()
    if a.reanalyse:
        src = json.load(open(a.reanalyse))
        out = a.reanalyse.replace('.json', '_reanalysis.json')
        if os.path.exists(out):
            sys.exit('refusing to overwrite %s' % out)
        json.dump({'source_run': src['run_id'], 'analysis_version': ANALYSIS_VERSION,
                   'analysis': analyse(src['records'])}, open(out, 'w'), indent=1)
        print(json.dumps(analyse(src['records'])['independence'], indent=1))
        return
    if a.run_id is None or a.domain is None:
        sys.exit('--run-id and --domain are required')
    if not 0 <= a.domain <= 232:
        sys.exit('invalid domain id')
    os.makedirs(OUT, exist_ok=True)
    if os.path.exists(os.path.join(OUT, a.run_id + '.json')):
        sys.exit('refusing to overwrite %s' % a.run_id)
    import rclpy
    from diagnostic_msgs.msg import DiagnosticArray
    from rosgraph_msgs.msg import Clock
    from rar_sim_bringup.provenance import source_identity
    from rar_sim_bringup.scenario_probe import sim_env
    from rar_sim_bringup.sim_process import SimSession, leftover_sim_processes

    env = sim_env(a.domain, 'rar_t10_%s_%d' % (a.run_id, os.getpid()))
    os.environ.update({k: env[k] for k in ('ROS_DOMAIN_ID', 'ROS_AUTOMATIC_DISCOVERY_RANGE', 'GZ_PARTITION')})
    worlds_before = set(glob.glob(os.path.join(tempfile.gettempdir(), 'rar_world_*.sdf')))
    res = {'run_id': a.run_id, 'domain_id': a.domain, 'source': source_identity(), 'windows': WINDOWS,
           'started': time.strftime('%Y-%m-%dT%H:%M:%S%z')}
    sim = SimSession(['ros2', 'launch', 'rar_sim_bringup', 'sim_headless.launch.py'], env,
                     os.path.join(OUT, 'launch_sim_%s.log' % a.run_id))
    demo = SimSession(['ros2', 'launch', 'rar_sim_bringup', 'sensor_health_demo.launch.py'], env,
                      os.path.join(OUT, 'launch_demo_%s.log' % a.run_id))
    sim.start()
    t0 = time.monotonic()
    while time.monotonic() - t0 < 90 and 'Entity creation successful' not in open(sim.log_path, errors='replace').read():
        time.sleep(0.2)
    res['sim_ready_wall_s'] = round(time.monotonic() - t0, 1)
    demo.start()
    rclpy.init()
    node = rclpy.create_node('t10_smoke_recorder', parameter_overrides=[
        rclpy.parameter.Parameter('use_sim_time', value=True)])
    recs, clock = [], {'t': 0.0}
    node.create_subscription(Clock, '/clock', lambda m: clock.update(t=m.clock.sec + m.clock.nanosec * 1e-9), 10)

    def on_diag(arr):
        t = arr.header.stamp.sec + arr.header.stamp.nanosec * 1e-9
        for s in arr.status:
            kv = {x.key: x.value for x in s.values}
            recs.append({'t': round(t, 4), 'name': s.name, 'level': s.level[0] if isinstance(s.level, bytes) else s.level,
                         'state': kv.get('state'), 'reasons': kv.get('reasons'), 'age_s': kv.get('age_s'),
                         'rate_hz': kv.get('rate_hz'), 'clock_stalled': kv.get('clock_stalled')})
    node.create_subscription(DiagnosticArray, '/diagnostics', on_diag, 100)
    node.create_subscription(DiagnosticArray, '/rar_fault/diagnostics', on_diag, 100)  # demo layout after t10s_02
    deadline = time.monotonic() + 150
    graph = None
    try:
        while time.monotonic() < deadline and clock['t'] < END_SIM_S:
            rclpy.spin_once(node, timeout_sec=0.05)
            if graph is None and clock['t'] > 15.0:
                graph = probe_graph(node)       # t10s_01: querying an undiscovered node raised; now recorded instead
        res['end_sim_s'] = clock['t']
    finally:
        node.destroy_node()
        rclpy.shutdown()
        res['demo_stop'] = demo.stop()
        res['demo_escalations'] = demo.escalations
        res['sim_stop'] = sim.stop()
        res['sim_gz_stop'] = sim.gz_stop
        res['sim_escalations'] = sim.escalations
    time.sleep(0.5)
    res['graph'] = graph
    res['leftover_gz_servers'] = leftover_sim_processes()
    res['new_world_files'] = sorted(set(glob.glob(os.path.join(tempfile.gettempdir(), 'rar_world_*.sdf'))) - worlds_before)
    res['records'] = recs
    res['analysis'] = analyse(recs)
    with open(os.path.join(OUT, a.run_id + '.json'), 'w') as f:
        json.dump(res, f, indent=1)
    print(json.dumps({k: res[k] for k in ('end_sim_s', 'demo_stop', 'sim_stop', 'sim_gz_stop', 'graph',
                                          'leftover_gz_servers', 'new_world_files')}, indent=1))
    print(json.dumps(res['analysis'], indent=1))


def probe_graph(node):
    names = ('sensor_health_live', 'sensor_health_faulted', 'fault_injector_lidar', 'fault_injector_imu',
             'fault_injector_odom')
    graph = {}
    for n in names:
        try:
            graph[n] = sorted(t for t, _ in node.get_publisher_names_and_types_by_node(n, '/'))
        except Exception as e:  # noqa: BLE001 - recorded, not fatal
            graph[n] = 'NOT DISCOVERED: %s' % type(e).__name__
    graph['_cmd_vel_publishers'] = node.count_publishers('/cmd_vel')
    graph['_scan_publishers'] = node.count_publishers('/scan')
    return graph


ANALYSIS_VERSION = 2   # v2 adds the cross-sensor independence check (verification review finding 3)


def analyse(recs):
    def series(prefix, sensor):
        return [r for r in recs if r['name'] == '%s: %s' % (prefix, sensor)]
    out = {'faulted': {}, 'live': {}}
    for sensor, wins in WINDOWS.items():
        s = series('sensor_health_faulted', sensor)
        rows = []
        for kind, start, end in wins:
            expect = 'STALE' if kind == 'drop' else 'INVALID'
            det = next((r for r in s if r['t'] >= start and r['state'] == expect), None)
            rec = next((r for r in s if r['t'] >= end and r['state'] == 'HEALTHY'), None)
            other = sorted({r['state'] for r in s if start <= r['t'] < end and r['state'] not in (expect, 'HEALTHY')})
            rows.append({'kind': kind, 'start': start, 'end': end, 'expected': expect,
                         'detected_at': det and det['t'], 'detection_latency_s': det and round(det['t'] - start, 4),
                         'reasons': det and det['reasons'], 'recovered_at': rec and rec['t'],
                         'recovery_latency_s': rec and round(rec['t'] - end, 4), 'other_states_in_window': other})
        out['faulted'][sensor] = rows
        live = series('sensor_health_live', sensor)
        first_ok = next((r['t'] for r in live if r['state'] == 'HEALTHY'), None)
        bad = [r for r in live if first_ok is not None and r['t'] > first_ok and r['state'] != 'HEALTHY']
        out['live'][sensor] = {'first_healthy_t': first_ok, 'non_healthy_after_first_healthy': len(bad),
                               'samples': len(live), 'first_non_healthy': bad[:3]}
    # Independence: while one sensor's fault window is active (plus 0.6 s for its own recovery), the OTHER sensors on
    # the faulted monitor must stay HEALTHY. Windows of different sensors do not overlap.
    out['independence'] = []
    for sensor, wins in WINDOWS.items():
        others = [o for o in WINDOWS if o != sensor]
        for kind, start, end in wins:
            rows = [r for o in others for r in series('sensor_health_faulted', o) if start <= r['t'] < end + 0.6]
            bad = [r for r in rows if r['state'] != 'HEALTHY']
            out['independence'].append({'faulted_sensor': sensor, 'kind': kind, 'window': [start, end + 0.6],
                                        'other_sensor_samples': len(rows), 'other_sensor_non_healthy': len(bad),
                                        'first_non_healthy': bad[:3]})
    return out


if __name__ == '__main__':
    main()

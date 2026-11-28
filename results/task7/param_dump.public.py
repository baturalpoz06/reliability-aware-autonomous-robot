# Publication-safe copy of results/task7/param_dump.py (prepared for publication, 2026-11-28). Names of local development tools and review roles were replaced by neutral descriptions, local paths were shortened and lines about local development-tool files were omitted; scientific content, data and decisions are unchanged. Original SHA-256 b54929978b532669e776611201793a93585fe74c9f260ad345be7016857bdf5d, kept in the local evidence archive.
"""Task 7: read back the effective controller_server parameters from a live nav2_headless launch (default start).

Added after the Nav2 lifecycle review review, which found that the effective values (MPPI time_steps, the shim
parameters, and the shim's own position-checker tolerance) had never been read back. Writes
results/task7/param_dump/controller_params.txt. Run from the repository root after `source install/setup.bash`.
"""

import os
import subprocess
import time

from rar_sim_bringup.scenario_probe import sim_env
from rar_sim_bringup.sim_process import SimSession, leftover_sim_processes

HERE = os.path.dirname(os.path.abspath(__file__))


def main():
    out_dir = os.path.join(HERE, 'param_dump')
    os.makedirs(out_dir, exist_ok=True)
    env = sim_env(205, 'rar_t7_params_%d' % os.getpid())
    log = os.path.join(out_dir, 'launch_param_dump.log')
    sim = SimSession(['ros2', 'launch', 'rar_sim_bringup', 'nav2_headless.launch.py'], env, log)
    sim.start()
    lines = []
    try:
        deadline = time.monotonic() + 90.0
        while time.monotonic() < deadline:
            time.sleep(1.0)
            if open(log, errors='replace').read().count('Managed nodes are active') >= 2:
                break
        cp = subprocess.run(['ros2', 'param', 'list', '--no-daemon', '--spin-time', '5', '/controller_server'], env=env,
                            capture_output=True, text=True, timeout=60)
        names = cp.stdout.split()
        lines.append('# param list rc=%s n=%d stderr=%s' % (cp.returncode, len(names), cp.stderr.strip()[-300:]))
        wanted = [n for n in names if n.startswith(('FollowPath.', 'general_goal_checker.', 'progress_checker.'))
                  and not n.startswith(('FollowPath.TrajectoryVisualizer', 'FollowPath.AckermannConstraints'))
                  and ('Critic' not in n)]
        for n in wanted:
            v = subprocess.run(['ros2', 'param', 'get', '--no-daemon', '--spin-time', '5', '/controller_server', n], env=env, capture_output=True,
                               text=True, timeout=30).stdout.strip()
            lines.append('%s = %s' % (n, v))
    finally:
        stop = sim.stop()
    time.sleep(0.5)
    lines.append('# stop=%s leftovers=%s' % (stop, leftover_sim_processes()))
    open(os.path.join(out_dir, 'controller_params.txt'), 'w').write('\n'.join(lines) + '\n')
    print('\n'.join(lines))


if __name__ == '__main__':
    main()

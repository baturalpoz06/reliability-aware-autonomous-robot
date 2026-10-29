"""Task 8 Stage 3: generate the comparison configurations from the package params (one block changed each).
  B  baseline: the package params (Task 7 frozen configuration + Task 8 robot_radius 0.25), byte-identical copy
  P  B + progress checker nav2_controller::PoseProgressChecker (0.5 m or 0.5 rad within 10 s counts as progress)
  S  B + global planner nav2_smac_planner::SmacPlanner2D (upstream example values; Task 7 Amendment 3 step 2)
Writes results/task8/configs/{B,P,S}.yaml and configs/SHA256SUMS. Run from the repository root.
"""
import hashlib
import os

SRC = 'src/rar_sim_bringup/params/nav2_params.yaml'
OUT = 'results/task8/configs'

PROGRESS_OLD = '''    progress_checker:
      plugin: "nav2_controller::SimpleProgressChecker"
      required_movement_radius: 0.5
      movement_time_allowance: 10.0
'''
PROGRESS_NEW = '''    progress_checker:
      plugin: "nav2_controller::PoseProgressChecker"  # RAR-T8-P: rotation in place also counts as progress
      required_movement_radius: 0.5
      required_movement_angle: 0.5  # RAR-T8-P: upstream default; 1 s at wz_max 0.5 rad/s
      movement_time_allowance: 10.0
'''
PLANNER_OLD = '''    GridBased:
      plugin: "nav2_navfn_planner::NavfnPlanner"
      tolerance: 0.5
      use_astar: false
      allow_unknown: true
'''
PLANNER_NEW = '''    GridBased:
      plugin: "nav2_smac_planner::SmacPlanner2D"  # RAR-T8-S: upstream example values (Task 7 Amendment 3 step 2)
      tolerance: 0.125
      downsample_costmap: false
      downsampling_factor: 1
      allow_unknown: true
      max_iterations: 1000000
      max_on_approach_iterations: 1000
      max_planning_time: 2.0
      cost_travel_multiplier: 2.0
      use_final_approach_orientation: false
      smoother:
        max_iterations: 1000
        w_smooth: 0.3
        w_data: 0.2
        tolerance: 1.0e-10
'''


def main():
    base = open(SRC).read()
    assert base.count(PROGRESS_OLD) == 1 and base.count(PLANNER_OLD) == 1
    os.makedirs(OUT, exist_ok=True)
    cfg = {'B': base, 'P': base.replace(PROGRESS_OLD, PROGRESS_NEW), 'S': base.replace(PLANNER_OLD, PLANNER_NEW)}
    lines = []
    for k, text in cfg.items():
        path = os.path.join(OUT, '%s.yaml' % k)
        if os.path.exists(path) and open(path).read() != text:
            raise SystemExit('refusing to overwrite a different %s' % path)
        with open(path, 'w') as f:
            f.write(text)
        lines.append('%s  %s' % (hashlib.sha256(text.encode()).hexdigest(), path))
    with open(os.path.join(OUT, 'SHA256SUMS'), 'w') as f:
        f.write('\n'.join(lines) + '\n')
    print('\n'.join(lines))


if __name__ == '__main__':
    main()

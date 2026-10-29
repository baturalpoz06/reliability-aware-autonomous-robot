"""Task 8.2: configurations generated from the package params (PREREGISTRATION.md §2, §3, §5).
  C25              package params at the start of Task 8.2 (robot_radius 0.25), byte-identical copy
  C27              C25 with robot_radius 0.27 in local_costmap and global_costmap (candidate; nothing else changes)
  <final>_ts12     final configuration + default_nav_to_pose_bt_xml = bt/..._timeout12s.xml (TS1 test-only tree)
  <final>_immobile final configuration + velocity_smoother bounds [0, 0, 0] (progress negative control)
The test-only tree is the production tree with msec="90000" -> msec="12000" (checked: the only difference).
  python3 results/task8_2/make_configs.py [--final C27|C25]   (repository root; never overwrites a different file)
"""
import hashlib
import os
import sys

SRC = 'src/rar_sim_bringup/params/nav2_params.yaml'
BT_SRC = 'src/rar_sim_bringup/behavior_trees/navigate_to_pose_w_replanning_and_recovery_timeout.xml'
OUT = 'results/task8_2/configs'
BT12 = os.path.abspath('results/task8_2/bt/navigate_to_pose_w_replanning_and_recovery_timeout12s.xml')
R_OLD = "      robot_radius: 0.25  # RAR: upstream 0.22; collision geometry reaches 0.237 m (rear box corners, Task 8)\n"
R_NEW = "      robot_radius: 0.27  # RAR-T82-C27: candidate (Task 8.2 footprint closure)\n"
BT_LINE = ('    default_nav_to_pose_bt_xml: "$(find-pkg-share rar_sim_bringup)/behavior_trees/'
           'navigate_to_pose_w_replanning_and_recovery_timeout.xml"')
SM_OLD = ('    max_velocity: [0.15, 0.0, 0.5]  # RAR: upstream [0.5, 0.0, 2.0]\n'
          '    min_velocity: [0.0, 0.0, -0.5]  # RAR: upstream [-0.5, 0.0, -2.0]\n')
SM_IMMOBILE = ('    max_velocity: [0.0, 0.0, 0.0]  # RAR-T82-NC: immobile negative control\n'
               '    min_velocity: [0.0, 0.0, 0.0]  # RAR-T82-NC: immobile negative control\n')


def write(path, text, lines):
    if os.path.exists(path) and open(path).read() != text:
        raise SystemExit('refusing to overwrite a different %s' % path)
    with open(path, 'w') as f:
        f.write(text)
    lines.append('%s  %s' % (hashlib.sha256(text.encode()).hexdigest(), path))


def main():
    final = sys.argv[sys.argv.index('--final') + 1] if '--final' in sys.argv else None
    base = open(SRC).read()
    lines = []
    if final is None:                                   # Stage 3: C25 / C27 from the unchanged package params
        assert base.count(R_OLD) == 2, 'expected robot_radius 0.25 in both costmaps'
        write(os.path.join(OUT, 'C25.yaml'), base, lines)
        write(os.path.join(OUT, 'C27.yaml'), base.replace(R_OLD, R_NEW), lines)
        bt = open(BT_SRC).read()
        assert bt.count('<Timeout msec="90000">') == 1
        write(BT12, bt.replace('<Timeout msec="90000">', '<Timeout msec="12000">'), lines)
    else:                                               # Stage 4/5: variants of the frozen package params
        assert base.count(BT_LINE) == 1 and base.count(SM_OLD) == 1
        write(os.path.join(OUT, '%s_ts12.yaml' % final),
              base.replace(BT_LINE, '    default_nav_to_pose_bt_xml: "%s"' % BT12), lines)
        write(os.path.join(OUT, '%s_immobile.yaml' % final), base.replace(SM_OLD, SM_IMMOBILE), lines)
    with open(os.path.join(OUT, 'SHA256SUMS'), 'a') as f:
        f.write('\n'.join(lines) + '\n')
    print('\n'.join(lines))


if __name__ == '__main__':
    main()

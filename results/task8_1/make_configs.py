"""Task 8.1 Stage 2: generate the progress-checking configurations from the package params (PREREGISTRATION.md §2).
  P             package params (= Task 8 frozen configuration), byte-identical copy
  R             P + bt_navigator default_nav_to_pose_bt_xml = bt/navigate_to_pose_w_replanning_and_recovery_timeout.xml
  *_immobile    velocity_smoother max_velocity = min_velocity = [0, 0, 0] (negative control: no motion reaches the robot)
  *_transblock  velocity_smoother linear bounds 0, angular +-0.5 rad/s (negative control: rotation only)
Writes results/task8_1/configs/*.yaml and configs/SHA256SUMS. Run from the repository root. Never overwrites a
different file.
"""
import hashlib
import os

SRC = 'src/rar_sim_bringup/params/nav2_params.yaml'
OUT = 'results/task8_1/configs'
BT = os.path.abspath('results/task8_1/bt/navigate_to_pose_w_replanning_and_recovery_timeout.xml')
BT_OLD = '    action_server_result_timeout: 900.0\n    navigators: ["navigate_to_pose", "navigate_through_poses"]\n'
BT_NEW = ('    action_server_result_timeout: 900.0\n'
          '    default_nav_to_pose_bt_xml: "%s"  # RAR-T81-R: default tree inside a 90 s Timeout\n'
          '    navigators: ["navigate_to_pose", "navigate_through_poses"]\n' % BT)
SM_OLD = ('    max_velocity: [0.15, 0.0, 0.5]  # RAR: upstream [0.5, 0.0, 2.0]\n'
          '    min_velocity: [0.0, 0.0, -0.5]  # RAR: upstream [-0.5, 0.0, -2.0]\n')
SM_IMMOBILE = ('    max_velocity: [0.0, 0.0, 0.0]  # RAR-T81-NC: immobile negative control\n'
               '    min_velocity: [0.0, 0.0, 0.0]  # RAR-T81-NC: immobile negative control\n')
SM_TRANSBLOCK = ('    max_velocity: [0.0, 0.0, 0.5]  # RAR-T81-NC: translation blocked, rotation allowed\n'
                 '    min_velocity: [0.0, 0.0, -0.5]  # RAR-T81-NC: translation blocked, rotation allowed\n')


def main():
    base = open(SRC).read()
    assert base.count(BT_OLD) == 1 and base.count(SM_OLD) == 1
    r = base.replace(BT_OLD, BT_NEW)
    cfg = {'P': base, 'R': r,
           'P_immobile': base.replace(SM_OLD, SM_IMMOBILE), 'P_transblock': base.replace(SM_OLD, SM_TRANSBLOCK),
           'R_immobile': r.replace(SM_OLD, SM_IMMOBILE), 'R_transblock': r.replace(SM_OLD, SM_TRANSBLOCK)}
    os.makedirs(OUT, exist_ok=True)
    lines = []
    for k, text in cfg.items():
        path = os.path.join(OUT, '%s.yaml' % k)
        if os.path.exists(path) and open(path).read() != text:
            raise SystemExit('refusing to overwrite a different %s' % path)
        with open(path, 'w') as f:
            f.write(text)
        lines.append('%s  %s' % (hashlib.sha256(text.encode()).hexdigest(), path))
    lines.append('%s  %s' % (hashlib.sha256(open(BT, 'rb').read()).hexdigest(), os.path.relpath(BT)))
    with open(os.path.join(OUT, 'SHA256SUMS'), 'w') as f:
        f.write('\n'.join(lines) + '\n')
    print('\n'.join(lines))


if __name__ == '__main__':
    main()

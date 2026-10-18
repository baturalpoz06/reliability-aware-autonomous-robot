"""The IMU override must stay a minimal patch of the installed upstream model."""

import difflib
import os
import xml.etree.ElementTree as ET

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
OVERRIDE = os.path.join(HERE, '..', 'models', 'turtlebot3_waffle_imu_fixed.sdf.xacro')   # IMU fix only, 0.287 reference
CANDIDATE = os.path.join(HERE, '..', 'models', 'turtlebot3_waffle_imu_sep288.sdf.xacro')  # default since Task 5
RAR = os.path.join(HERE, '..', 'models', 'turtlebot3_waffle_rar.sdf.xacro')                 # default since Task 6.1
LAUNCH = os.path.join(HERE, '..', 'launch', 'sim_headless.launch.py')
WATCHDOG_CMAKE = os.path.join(HERE, '..', '..', 'rar_gz_watchdog', 'CMakeLists.txt')
UPSTREAM = '/opt/ros/jazzy/share/nav2_minimal_tb3_sim/urdf/gz_waffle.sdf.xacro'


def _lines(path):
    with open(path) as f:
        return f.read().splitlines()


@pytest.mark.skipif(not os.path.exists(UPSTREAM), reason='nav2_minimal_tb3_sim not installed')
def test_override_only_adds_imu_joint_inertial_and_comments():
    diff = list(difflib.unified_diff(_lines(UPSTREAM), _lines(OVERRIDE), lineterm='', n=0))
    removed = [d for d in diff if d.startswith('-') and not d.startswith('---')]
    added = [d[1:].strip() for d in diff if d.startswith('+') and not d.startswith('+++')]
    assert removed == [], 'override must not delete or change upstream lines: %s' % removed
    joined = '\n'.join(added)
    assert '<joint name="imu_joint" type="fixed">' in joined
    assert '<parent>base_link</parent>' in joined and '<child>imu_link</child>' in joined
    assert '<mass>0.001</mass>' in joined
    # Added lines are only comments, the joint and the inertial block.
    allowed_tags = ('<joint', '</joint>', '<parent>', '<child>', '<inertial>', '</inertial>', '<mass>',
                    '<inertia>', '</inertia>', '<ixx>', '<ixy>', '<ixz>', '<iyy>', '<iyz>', '<izz>')
    in_comment = False
    for line in added:
        if line.startswith('<!--'):
            in_comment = not line.endswith('-->')
            continue
        if in_comment:
            in_comment = not line.endswith('-->')
            continue
        assert line == '' or line.startswith(allowed_tags), 'unexpected added line: %r' % line


def test_override_imu_link_attached_with_small_inertial():
    # xacro:arg is the only xacro construct and does not affect this structural check.
    model = ET.parse(OVERRIDE).getroot().find('model')
    joints = {j.get('name'): j for j in model.findall('joint')}
    assert joints['imu_joint'].get('type') == 'fixed'
    assert joints['imu_joint'].findtext('parent') == 'base_link'
    assert joints['imu_joint'].findtext('child') == 'imu_link'
    imu_link = [link for link in model.findall('link') if link.get('name') == 'imu_link'][0]
    assert float(imu_link.findtext('inertial/mass')) == 0.001
    for k in ('ixx', 'iyy', 'izz'):
        assert float(imu_link.findtext('inertial/inertia/' + k)) == 1e-5
    for k in ('ixy', 'ixz', 'iyz'):
        assert float(imu_link.findtext('inertial/inertia/' + k)) == 0.0
    assert imu_link.find("sensor[@type='imu']") is not None
    children = [j.findtext('child') for j in model.findall('joint')]
    assert all(link.get('name') in children for link in model.findall('link')
               if link.get('name') != 'base_footprint'), 'every link except the root must be jointed'


def _diff(a, b):
    d = list(difflib.unified_diff(_lines(a), _lines(b), lineterm='', n=0))
    removed = [x[1:].strip() for x in d if x.startswith('-') and not x.startswith('---')]
    added = [x[1:].strip() for x in d if x.startswith('+') and not x.startswith('+++')]
    return removed, added


def test_candidate_differs_from_imu_reference_only_by_wheel_separation():
    removed, added = _diff(OVERRIDE, CANDIDATE)
    assert removed == ['<wheel_separation>0.287</wheel_separation>']
    code = [a for a in added if not a.startswith('<!--')]
    assert code == ['<wheel_separation>0.288</wheel_separation>'], added


@pytest.mark.skipif(not os.path.exists(UPSTREAM), reason='nav2_minimal_tb3_sim not installed')
def test_default_model_differs_from_upstream_by_imu_fix_and_wheel_separation_only():
    """The approved differences from upstream are (1) the IMU joint + inertial and (2) wheel_separation 0.288."""
    removed, added = _diff(UPSTREAM, CANDIDATE)
    assert removed == ['<wheel_separation>0.287</wheel_separation>'], removed
    assert '<wheel_separation>0.288</wheel_separation>' in added
    assert '<joint name="imu_joint" type="fixed">' in added and '<mass>0.001</mass>' in added
    # nothing else numeric changes: wheel centres stay at y = +-0.144 and the radius at 0.033
    assert any(' 0.144 ' in a for a in _lines(CANDIDATE)) and '<wheel_radius>0.033</wheel_radius>' in _lines(CANDIDATE)[
        [i for i, l in enumerate(_lines(CANDIDATE)) if 'wheel_radius' in l][0]].strip()


def test_wheel_separation_equals_wheel_centre_distance():
    """0.288 m must equal the distance between the wheel link centres in the SDF (joint y offsets +-0.144)."""
    import re
    text = open(CANDIDATE).read()
    ys = [float(m) for m in re.findall(r'<joint name="wheel_(?:left|right)_joint".*?<pose>0\.0 (-?[0-9.]+) ', text, re.S)]
    assert sorted(ys) == [-0.144, 0.144]
    sep = float(re.search(r'<wheel_separation>([0-9.]+)</wheel_separation>', text).group(1))
    assert abs(sep - (max(ys) - min(ys))) < 1e-9


def test_launch_default_is_the_watchdog_model():
    import re
    text = open(LAUNCH).read()
    m = re.search(r"'robot_sdf',\s*default_value=os\.path\.join\(pkg, 'models', '([^']+)'\)", text)
    assert m and m.group(1) == 'turtlebot3_waffle_rar.sdf.xacro', m and m.group(1)
    assert 'GZ_SIM_SYSTEM_PLUGIN_PATH' in text and "get_package_prefix('rar_gz_watchdog')" in text


def test_watchdog_model_differs_from_candidate_only_by_watchdog():
    """Task 6.1: the only approved change to the Task 5 model is the watchdog block and DiffDrive's input topic."""
    removed, added = _diff(CANDIDATE, RAR)
    assert removed == ['<topic>$(arg namespace)/cmd_vel</topic>'], removed
    code, in_comment = [], False
    for a in added:
        if a.startswith('<!--') or in_comment:
            in_comment = not a.endswith('-->')
            continue
        code.append(a)
    assert code == ['<plugin', 'filename="rar_cmd_vel_watchdog"', 'name="rar_gz_watchdog::CmdVelWatchdog">',
                    '<input_topic>$(arg namespace)/cmd_vel</input_topic>',
                    '<output_topic>$(arg namespace)/cmd_vel_guarded</output_topic>',
                    '<status_topic>$(arg namespace)/cmd_vel_watchdog/status</status_topic>',
                    '<timeout>0.25</timeout>', '<zero_repeat_period>0.1</zero_repeat_period>',
                    '<status_period>0.5</status_period>', '</plugin>', '',
                    '<topic>$(arg namespace)/cmd_vel_guarded</topic>'], code


def test_watchdog_feeds_diffdrive_and_matches_the_checks():
    from rar_sim_bringup import watchdog_checks as wc
    model = ET.parse(RAR).getroot().find('model')
    plugins = {p.get('name'): p for p in model.findall('plugin')}
    wd, dd = plugins['rar_gz_watchdog::CmdVelWatchdog'], plugins['gz::sim::systems::DiffDrive']
    assert wd.findtext('output_topic') == dd.findtext('topic')            # the watchdog is DiffDrive's only feed
    assert wd.findtext('input_topic') != dd.findtext('topic')
    assert float(wd.findtext('timeout')) == wc.T_WD                      # experiments evaluate the same timeout
    assert float(dd.findtext('max_linear_acceleration')) == wc.A_LIN
    assert float(dd.findtext('max_angular_acceleration')) == wc.A_ANG
    names = [p.get('name') for p in model.findall('plugin')]
    assert names.index('rar_gz_watchdog::CmdVelWatchdog') < names.index('gz::sim::systems::DiffDrive')
    # the SDF filename is the library built by rar_gz_watchdog
    assert 'add_library(rar_cmd_vel_watchdog SHARED' in open(WATCHDOG_CMAKE).read()
    assert wd.get('filename') == 'rar_cmd_vel_watchdog'


def test_nav2_launch_cannot_select_the_no_watchdog_model():
    """Task 6.7: Nav2 bring-up inherits sim_headless's default (the watchdog model) and never names another model."""
    text = open(os.path.join(HERE, '..', 'launch', 'nav2_headless.launch.py')).read()
    assert 'robot_sdf' not in text and 'sep288' not in text and 'imu_fixed' not in text
    assert "'sim_headless.launch.py'" in text


def test_watchdog_model_config_is_within_the_validated_bounds():
    """Task 6.7: the model's values satisfy the plugin's validation bounds (results/task6_7/PREREGISTRATION.md §3)."""
    wd = {p.get('name'): p for p in ET.parse(RAR).getroot().find('model').findall('plugin')}[
        'rar_gz_watchdog::CmdVelWatchdog']
    timeout, repeat, status = (float(wd.findtext(k)) for k in ('timeout', 'zero_repeat_period', 'status_period'))
    assert 0.01 <= timeout <= 0.5 and 0.01 <= repeat <= timeout and 0.01 <= status <= 10.0
    assert sorted(c.tag for c in wd) == sorted(['input_topic', 'output_topic', 'status_topic', 'timeout',
                                                'zero_repeat_period', 'status_period'])


def test_failclosed_variants_each_change_the_model_exactly_once():
    """Each simulated defect must really alter the watchdog model (an absent anchor would test the valid model)."""
    from rar_sim_bringup.watchdog_experiment import FAILCLOSED_VARIANTS
    text = open(RAR).read()
    for name, (old, new, loads, pattern) in FAILCLOSED_VARIANTS.items():
        assert text.count(old) == 1, name
        assert (old == new) == (name == 'valid_control') and loads == (name == 'valid_control'), name
        assert (pattern is None) == (name == 'valid_control'), name

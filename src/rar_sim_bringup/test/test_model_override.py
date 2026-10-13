"""The IMU override must stay a minimal patch of the installed upstream model."""

import difflib
import os
import xml.etree.ElementTree as ET

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
OVERRIDE = os.path.join(HERE, '..', 'models', 'turtlebot3_waffle_imu_fixed.sdf.xacro')   # IMU fix only, 0.287 reference
CANDIDATE = os.path.join(HERE, '..', 'models', 'turtlebot3_waffle_imu_sep288.sdf.xacro')  # default since Task 5
LAUNCH = os.path.join(HERE, '..', 'launch', 'sim_headless.launch.py')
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


def test_launch_default_is_the_candidate_model():
    assert 'turtlebot3_waffle_imu_sep288.sdf.xacro' in open(LAUNCH).read()

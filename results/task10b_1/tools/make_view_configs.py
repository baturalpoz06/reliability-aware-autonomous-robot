"""Generate the Gazebo GUI layout and RViz view used for the Task 10B.1 video (visual presentation only: no simulation,
robot, Nav2 or safety parameter is touched). Output: results/task10b_1/video/{gz_gui.config,rviz_view.rviz}.

  python3 results/task10b_1/tools/make_view_configs.py
"""

import os
import re

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'video')
GZ_DEFAULT = '/opt/ros/jazzy/opt/gz_sim_vendor/share/gz/gz-sim8/gui/gui.config'
RVIZ_DEFAULT = '/opt/ros/jazzy/share/nav2_bringup/rviz/nav2_default_view.rviz'
KEEP = ('MinimalScene', 'GzSceneManager', 'InteractiveViewControl', 'CameraTracking', 'MarkerManager',
        'VisualizationCapabilities', 'WorldStats')
GOAL_DISPLAY = """    - Alpha: 1
      Axes Length: 0.3
      Axes Radius: 0.03
      Class: rviz_default_plugins/Pose
      Color: 0; 255; 0
      Enabled: true
      Head Length: 0.25
      Head Radius: 0.12
      Name: Demo goal (visual marker only)
      Shaft Length: 0.5
      Shaft Radius: 0.05
      Shape: Arrow
      Topic:
        Depth: 5
        Durability Policy: Transient Local
        History Policy: Keep Last
        Reliability Policy: Reliable
        Value: /rar_demo/goal_marker
      Value: true
"""


def main():
    os.makedirs(OUT, exist_ok=True)
    text = open(GZ_DEFAULT).read()
    blocks = re.findall(r'<plugin filename="([^"]+)".*?</plugin>', text, flags=re.S)
    for m in list(re.finditer(r'<plugin filename="([^"]+)".*?</plugin>\s*', text, flags=re.S)):
        if m.group(1) not in KEEP:
            text = text.replace(m.group(0), '')
    text = re.sub(r'<width>\d+</width>', '<width>1280</width>', text, count=1)
    text = re.sub(r'<height>\d+</height>', '<height>720</height>', text, count=1)
    text = re.sub(r'<camera_pose>[^<]*</camera_pose>', '<camera_pose>-1.4 -2.6 2.3 0 0.7 1.5708</camera_pose>', text)
    open(os.path.join(OUT, 'gz_gui.config'), 'w').write(text)
    r = open(RVIZ_DEFAULT).read()
    r = r.replace('Scale: 54', 'Scale: 170').replace('X: -5.409999847412109', 'X: -1.0')
    assert 'Scale: 170' in r and 'X: -1.0' in r
    r = r.replace('  Displays:\n    - Alpha: 0.5\n      Cell Size: 1', '  Displays:\n' + GOAL_DISPLAY + '    - Alpha: 0.5\n      Cell Size: 1', 1)
    assert 'rar_demo/goal_marker' in r
    open(os.path.join(OUT, 'rviz_view.rviz'), 'w').write(r)
    print('plugins in default config:', blocks)


if __name__ == '__main__':
    main()

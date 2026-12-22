"""Run with python3 test/check_frames.py in a ROS environment with xacro."""
from pathlib import Path
import xml.etree.ElementTree as ET
import xacro
import yaml

root = Path(__file__).resolve().parents[1]
doc = xacro.process_file(str(root / 'urdf/sensors.xacro'))
robot = ET.fromstring(doc.toxml())
links = [link.get('name') for link in robot.findall('link')]
joints = robot.findall('joint')
assert len(set(links)) == len(links) == len(joints)
assert len({j.get('name') for j in joints}) == len(joints)
by_child = {j.find('child').get('link'): j for j in joints}
assert set(links) == set(by_child)

def check(parent, child, pose=None):
    joint = by_child[child]
    assert joint.get('type') == 'fixed'
    assert joint.find('parent').get('link') == parent, child
    origin = joint.find('origin')
    if origin is None:
        origin = ET.Element('origin')
    for attr, keys in [('xyz', 'xyz'), ('rpy', ('roll', 'pitch', 'yaw'))]:
        actual = list(map(float, origin.get(attr, '0 0 0').split()))
        assert actual == ([pose[k] for k in keys] if pose else [0]*3), child

for filename in ['sensors_calibration.yaml', 'sensor_kit_calibration.yaml']:
    for parent, children in yaml.safe_load((root/'config'/filename).read_text()).items():
        for child, pose in children.items():
            check(parent, child, pose)
            if child.endswith('/camera_link'):
                assert by_child[child.replace('/camera_link', '/camera_optical_link')].find('parent').get('link') == child

for i, direction in enumerate(['top', 'front', 'rear', 'left', 'right'], 1):
    old = f'mid360_l{i}'
    check(f'lidar_{direction}_link', old+'_base_link')
    check(old+'_base_link', old)
print(f'OK: {len(links)} links attached under external base_link')

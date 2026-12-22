"""Check the co-registered yard and exercise spawn responses without running Gazebo."""
import ast
from pathlib import Path
import runpy
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import MagicMock, patch
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parents[1]


class YardTest(unittest.TestCase):
    def test_grid_matches_world(self):
        directory = ROOT / 'map'
        metadata = dict(line.split(': ', 1) for line in
                        (directory / 'grid_map.yaml').read_text().splitlines())
        x0, y0, yaw = ast.literal_eval(metadata['origin'])
        step = float(metadata['resolution'])
        self.assertEqual((yaw, metadata['negate']), (0, '0'))
        pgm = (directory / metadata['image']).read_bytes()
        magic, size, maximum, pixels = pgm.split(b'\n', 3)
        self.assertEqual((magic, maximum), (b'P5', b'255'))
        width, height = map(int, size.split())
        self.assertEqual(len(pixels), width * height)
        boxes = []
        for model in ET.parse(ROOT / 'worlds/yard.world').findall('world/model'):
            if model.get('name') == 'yard_floor':
                continue
            x, y, _, roll, pitch, heading = map(float, model.findtext('pose').split())
            self.assertEqual((roll, pitch, heading), (0, 0, 0))
            dx, dy, _ = map(float, model.findtext('link/collision/geometry/box/size').split())
            boxes.append((x - dx / 2, x + dx / 2, y - dy / 2, y + dy / 2))
        for row in range(height):
            y = y0 + (height - row - 0.5) * step
            spans = [(lo, hi) for lo, hi, bottom, top in boxes if bottom < y < top]
            expected = bytes(0 if any(lo < x < hi for lo, hi in spans) else 254
                             for x in (x0 + (i + 0.5) * step for i in range(width)))
            self.assertEqual(pixels[row * width:(row + 1) * width], expected, f'y={y}')
        self.assertEqual(pixels[(height - 1 - int(-y0 / step)) * width + int(-x0 / step)], 254)


class SpawnTest(unittest.TestCase):
    def setUp(self):
        modules = {name: MagicMock() for name in (
            'rclpy', 'rclpy.qos', 'rclpy.utilities', 'anlorx_vehicle_msgs.msg',
            'gazebo_msgs.srv', 'sensor_msgs.msg')}
        with patch.dict(sys.modules, modules):
            self.script = runpy.run_path(str(ROOT / 'four_ws_gazebo/spawn_four_ws.py'))
        self.ros = modules['rclpy']
        self.node = MagicMock()
        self.node.count_publishers.return_value = 0
        self.node.count_services.return_value = 1
        self.client = self.node.create_client.return_value
        self.response = self.client.call_async.return_value.result.return_value
        self.response.success = False
        self.response.status_message = 'Entity [four_ws] already exists.'
        self.node.get_publishers_info_by_topic.side_effect = lambda topic: [
            SimpleNamespace(node_name=self.script['PLUGINS'][topic])]

    def run_spawn(self):
        self.script['spawn'](self.node, [1., -2., 0.205, 0.])

    def publish(self, stamp):
        header = SimpleNamespace(frame_id='base_link', stamp=SimpleNamespace(sec=stamp, nanosec=0))
        for call in self.node.create_subscription.call_args_list:
            call.args[2](SimpleNamespace(header=header, width=1))

    def test_success_sends_one_request(self):
        self.response.success = True
        self.run_spawn()
        self.client.call_async.assert_called_once()
        request = self.client.call_async.call_args.args[0]
        self.assertEqual(request.name, 'four_ws')
        self.assertEqual(request.initial_pose.position.y, -2.)
        self.node.create_subscription.assert_not_called()

    def test_duplicate_with_live_plugins(self):
        stamps = iter([1, 2])
        self.ros.spin_once.side_effect = lambda *a, **kw: self.publish(next(stamps))
        self.run_spawn()
        self.client.call_async.assert_called_once()
        self.assertEqual(self.node.get_publishers_info_by_topic.call_count, 2)

    def test_duplicate_with_frozen_feedback(self):
        self.ros.ok.side_effect = [True, True, False]
        self.ros.spin_once.side_effect = lambda *a, **kw: self.publish(1)
        with self.assertRaisesRegex(RuntimeError, 'missing live feedback'):
            self.run_spawn()

    def test_multiple_sources(self):
        self.node.count_services.return_value = 2
        with self.assertRaisesRegex(RuntimeError, 'Multiple simulators'):
            self.run_spawn()
        self.client.call_async.assert_not_called()

    def test_duplicate_with_multiple_cloud_publishers(self):
        stamps = iter([1, 2])
        self.ros.spin_once.side_effect = lambda *a, **kw: self.publish(next(stamps))
        self.node.get_publishers_info_by_topic.side_effect = lambda topic: [
            SimpleNamespace(node_name=self.script['PLUGINS'][topic])
        ] * (2 if topic == self.script['CLOUD'] else 1)
        with self.assertRaisesRegex(RuntimeError, 'single publisher four_ws_mid360'):
            self.run_spawn()

    def test_active_vehicle_before_request(self):
        self.node.count_publishers.side_effect = lambda topic: int(topic == self.script['STATUS'])
        with self.assertRaisesRegex(RuntimeError, 'already active'):
            self.run_spawn()
        self.client.call_async.assert_not_called()

    def test_no_spawn_server(self):
        self.client.wait_for_service.return_value = False
        with self.assertRaisesRegex(RuntimeError, 'service unavailable'):
            self.run_spawn()
        self.client.call_async.assert_not_called()

    def test_reject_other_failure(self):
        self.response.status_message = 'Invalid URDF'
        with self.assertRaisesRegex(RuntimeError, 'Invalid URDF'):
            self.run_spawn()
        self.node.create_subscription.assert_not_called()


if __name__ == '__main__':
    unittest.main()

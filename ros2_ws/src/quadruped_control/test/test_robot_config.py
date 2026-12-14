"""Tester les paramètres et le plan de lancement sans matériel ni ROS."""
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from quadruped_control.robot_config import read_config, settings, validate
from quadruped_control.startup import describe, plan

FILE = Path(__file__).resolve().parents[1] / 'config' / 'robot.yaml'


class ConfigTests(unittest.TestCase):
    def setUp(self):
        self.data = read_config(FILE)

    def test_base_only(self):
        flags = {key: key in ('use_serial', 'use_camera', 'use_web_video')
                 for key in self.data['startup']}
        self.assertEqual([n[3] for n in plan(self.data, overrides=flags)],
                         ['serial_bridge', 'camera', 'web_video_server'])

    def test_independent_lidar_guard(self):
        overrides = dict(use_lidar=True, use_behaviors=True, use_lidar_guard=False)
        active = {n[3] for n in plan(self.data, overrides=overrides)}
        self.assertIn('sllidar_node', active)
        self.assertNotIn('obstacle_stop', active)
        behaviors = plan(self.data, True, dict(use_imu=False, use_lidar_guard=True,
                                               use_detection=False))
        self.assertEqual([n[3] for n in behaviors], ['obstacle_stop'])

    def test_duplicate_ports(self):
        self.data['sllidar_node']['serial_port'] = self.data['serial_bridge']['serial_port']
        with self.assertRaisesRegex(ValueError, 'port série'):
            plan(self.data, overrides=dict(use_serial=True, use_lidar=True))
        self.data['imu_subscriber']['port'] = self.data['lidar_subscriber']['port']
        with self.assertRaisesRegex(ValueError, 'port TCP'):
            plan(self.data, overrides=dict(use_imu_web=True, use_lidar_web=True))

    def test_invalid_settings(self):
        for name, changes in [
                ('object_detector', dict(nms_threshold=1.1)),
                ('object_detector', dict(trigger_word='STOP')),
                ('object_detector', dict(trigger_word='R7')),
                ('telecommande', dict(max_level=8)),
                ('obstacle_stop', dict(consecutive_scans=0)),
                ('imu_monitor', dict(stop_on_fall='false')),
                ('imu_monitor', dict(up_axis='-x', forward_axis='+x')),
                ('imu_monitor', dict(unknown=1)),
                ('imu_subscriber', dict(refresh_ms=-1))]:
            with self.subTest(name=name, changes=changes), self.assertRaises(ValueError):
                validate(name, dict(self.data[name], **changes))

    def test_duplicate_key(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'robot.yaml'
            path.write_text('startup: 1\nstartup: 2\n')
            with self.assertRaisesRegex(ValueError, 'répétée'):
                read_config(path)

    def test_cli_override(self):
        class Node:
            def declare_parameter(self, key, value, **kw):
                setattr(self, key, value)

            def get_parameter(self, key):
                from types import SimpleNamespace
                value = 0.73 if key == 'confidence_threshold' else getattr(self, key)
                return SimpleNamespace(value=value)

        with patch.dict('os.environ', QUAD_NAV_CONFIG=str(FILE)):
            p = settings(Node(), 'object_detector')
            self.assertEqual(p.confidence_threshold, 0.73)
            self.assertEqual(p.model_dir, self.data['object_detector']['model_dir'])

    def test_warnings(self):
        self.data['imu_monitor']['stop_on_fall'] = True
        text = describe(self.data, plan(self.data, True, {'use_imu': True}))
        self.assertIn('coupure du couple', text)
        self.assertIn('source externe', text)

"""Tester les paliers sans ROS ni robot."""

import unittest
from quadruped_control.remote import Steps


class RemoteTests(unittest.TestCase):
    def setUp(self):
        self.steps = Steps(0.6, 10.0, limit=4)

    def test_both_directions_and_limits(self):
        keys = [1] * 5 + [-1] * 9 + [1] * 5
        commands = [self.steps.press(k, i) for i, k in enumerate(keys)]
        self.assertEqual(commands, [
            'f1', 'f2', 'f3', 'f4', None, 'f3', 'f2', 'f1', 'stand',
            'r1', 'r2', 'r3', 'r4', None, 'r3', 'r2', 'r1', 'stand', 'f1'])

    def test_fast_levels_bounded_in_both_directions(self):
        for direction, prefix in ((1, 'f'), (-1, 'r')):
            steps = Steps(0.6, 10)
            for i in range(1, 8):
                self.assertEqual(steps.press(direction, i), f'{prefix}{i}')
            self.assertIsNone(steps.press(direction, 8))

    def test_auto_repeat_near_neutral(self):
        self.assertEqual(self.steps.press(-1, 0), 'r1')
        self.assertEqual(self.steps.press(1, 0.1), 'stand')
        for i in range(2, 30):
            self.assertIsNone(self.steps.press(1, i / 10))
        self.assertEqual(self.steps.press(1, 4), 'f1')

    def test_idle_and_external_halt(self):
        self.steps.press(1, 1)
        self.assertFalse(self.steps.expired(10))
        self.assertTrue(self.steps.expired(11))
        self.assertEqual(self.steps.halt(11), 'stand')
        self.assertIsNone(self.steps.press(-1, 11.1))
        self.assertEqual(self.steps.press(-1, 12), 'r1')

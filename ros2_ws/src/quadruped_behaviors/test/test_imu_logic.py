"""Tests de la détection IMU avec des mesures simulées à 50 Hz (sans ROS)."""

import math
import unittest

from quadruped_behaviors.imu_logic import ImuEventDetector

G = 9.81
DT = 0.02


def run(detector, t0, duration, acc_fn, gyro_fn=lambda t: (0.0, 0.0, 0.0)):
    events, t = [], t0
    while t < t0 + duration - 1e-9:
        events += detector.update(t, acc_fn(t), gyro_fn(t))
        t += DT
    return events, t


def kinds(events, wanted=None):
    return [e.kind for e in events if wanted is None or e.kind in wanted]


def walking_acc(t):
    # Oscillation avant/arrière normale d'un trot à 2 Hz.
    return (2.0 * math.sin(2 * math.pi * 2.0 * t), 0.0, G)


class ImuLogicTest(unittest.TestCase):

    def test_level_robot_has_no_event(self):
        d = ImuEventDetector()
        events, _ = run(d, 0.0, 3.0, lambda t: (0.0, 0.0, G))
        self.assertEqual(events, [])
        self.assertLess(d.tilt_deg, 1.0)

    def test_fall_then_recover(self):
        d = ImuEventDetector()
        _, t = run(d, 0.0, 1.0, lambda t: (0.0, 0.0, G))
        events, t = run(d, t, 2.0, lambda t: (G, 0.0, 0.0))  # Couché sur le nez.
        self.assertEqual(kinds(events, {'FALL'}), ['FALL'])
        events, _ = run(d, t, 3.0, lambda t: (0.0, 0.0, G))
        self.assertEqual(kinds(events, {'RECOVERED'}), ['RECOVERED'])

    def test_horizontal_hit_is_detected_with_direction(self):
        d = ImuEventDetector()
        _, t = run(d, 0.0, 1.0, lambda t: (0.0, 0.0, G))
        events = d.update(t, (-30.0, 0.0, G), (0.0, 0.0, 0.0))  # Poussé vers l'arrière.
        self.assertEqual(kinds(events), ['IMPACT'])
        self.assertIn('poussee=arriere', events[0].detail)

    def test_vertical_footfall_is_not_an_impact(self):
        d = ImuEventDetector()
        _, t = run(d, 0.0, 1.0, lambda t: (0.0, 0.0, G))
        self.assertEqual(d.update(t, (0.0, 0.0, G + 30.0), (0.0, 0.0, 0.0)), [])

    def test_drift_left_and_right(self):
        for yaw, expected in ((0.2, 'DRIFT_LEFT'), (-0.2, 'DRIFT_RIGHT')):
            d = ImuEventDetector()
            bias = 0.01
            _, t = run(d, 0.0, 10.0, lambda t: (0.0, 0.0, G), lambda t: (0.0, 0.0, bias))
            d.set_walking(True)
            events, _ = run(d, t, 2.0, walking_acc, lambda t: (0.0, 0.0, bias + yaw))
            self.assertEqual(kinds(events, {'DRIFT_LEFT', 'DRIFT_RIGHT'}), [expected])

    def test_gyro_bias_alone_is_not_a_drift(self):
        d = ImuEventDetector()
        gyro = lambda t: (0.0, 0.0, 0.01)
        _, t = run(d, 0.0, 10.0, lambda t: (0.0, 0.0, G), gyro)
        d.set_walking(True)
        events, _ = run(d, t, 10.0, walking_acc, gyro)
        self.assertEqual(kinds(events, {'DRIFT_LEFT', 'DRIFT_RIGHT'}), [])

    def test_stuck_when_walking_without_forward_motion(self):
        d = ImuEventDetector()
        _, t = run(d, 0.0, 1.0, lambda t: (0.0, 0.0, G))
        d.set_walking(True)
        events, t = run(d, t, 6.0, walking_acc)
        self.assertEqual(kinds(events, {'STUCK'}), [])
        events, _ = run(d, t, 4.0, lambda t: (0.0, 0.0, G))
        self.assertEqual(kinds(events, {'STUCK'}), ['STUCK'])

    def test_no_stuck_when_standing(self):
        d = ImuEventDetector()
        events, _ = run(d, 0.0, 10.0, lambda t: (0.0, 0.0, G))
        self.assertEqual(kinds(events, {'STUCK'}), [])


if __name__ == '__main__':
    unittest.main()

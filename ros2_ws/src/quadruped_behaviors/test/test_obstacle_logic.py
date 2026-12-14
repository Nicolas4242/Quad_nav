"""Tests de la recherche d'obstacle et de la décision d'arrêt (sans ROS)."""

import math
import unittest

from quadruped_behaviors.obstacle_logic import ObstacleGuard, closest_in_sector


def scan(points, n=360):
    """Relevé de 360 rayons (1° chacun, de -180°) ; points = {angle_deg: distance}."""
    ranges = [math.inf] * n
    for angle_deg, distance in points.items():
        ranges[int(angle_deg) + 180] = distance
    return ranges, -math.pi, 2 * math.pi / n


def closest(points, forward_deg=0.0, half_deg=45.0):
    ranges, a0, inc = scan(points)
    return closest_in_sector(ranges, a0, inc, 0.05, 12.0, math.radians(forward_deg),
                             math.radians(half_deg), 0.15)


class ObstacleLogicTest(unittest.TestCase):

    def test_only_front_sector_counts(self):
        result = closest({0: 2.0, 30: 1.5, 90: 0.4, 180 - 1: 0.3})
        self.assertAlmostEqual(result[0], 1.5)

    def test_robot_body_and_invalid_values_are_ignored(self):
        self.assertIsNone(closest({0: 0.1, 10: math.nan, 20: 50.0}))

    def test_sector_wraps_around_pi(self):
        result = closest({170: 0.8, -170: 0.9, 0: 0.5}, forward_deg=180.0, half_deg=20.0)
        self.assertAlmostEqual(result[0], 0.8)

    def test_direction_change_requires_new_scans(self):
        guard = ObstacleGuard(1.0, consecutive_scans=2)
        self.assertFalse(guard.update(0.7, walking=True))
        guard.reset()
        self.assertFalse(guard.update(0.4, walking=True))
        self.assertTrue(guard.update(0.4, walking=True))

    def test_guard_needs_consecutive_scans_while_walking(self):
        guard = ObstacleGuard(1.0, consecutive_scans=2)
        self.assertFalse(guard.update(0.8, walking=True))
        self.assertTrue(guard.update(0.8, walking=True))
        self.assertFalse(guard.update(0.8, walking=False))
        self.assertFalse(guard.update(2.0, walking=True))
        self.assertFalse(guard.update(None, walking=True))


if __name__ == '__main__':
    unittest.main()
